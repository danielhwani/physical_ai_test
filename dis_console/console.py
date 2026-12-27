"""DIS 시나리오 콘솔 (문서 §10, 가장 기본 구성): 실행 중인 시뮬레이터에 시나리오 이벤트를 넣는다.

    python -m sim.runner scenarios/dis_console.yaml --dis-port 3000 --rviz      # 시뮬레이터 (터미널 1)
    python -m dis_console.console --sim 127.0.0.1:3000                           # 콘솔 (터미널 2)
    python -m dis_console.console --send "cmd 0.3" --send "rut 2.0 @8"           # 명령을 차례로 보내고 끝내기

핸드셰이크 (DIS_test와 같음): 요청마다 Request ID. 1초 안에 응답이 없으면 같은 Request ID, 같은 바이트로 3번까지 재전송.
Pending을 받은 뒤 3초 동안 아무 응답이 없으면 같은 Request ID로 상태 재질의 (시뮬레이터는 다시 실행하지 않고 마지막 응답을 보낸다).
좌표는 시뮬레이터 세계 좌표 (m), 시각은 시뮬레이션 시각 (s).
"""
import argparse
import json
import math
import re
import socket
import sys
import threading
import time
from pathlib import Path

from . import auth
from . import envelope as E
from . import protocol as P

RESPONSE_TIMEOUT, RETRIES = 1.0, 3
POLL_S, FINAL_TIMEOUT = 3.0, 30.0
RESULT_NAMES = {v: k for k, v in E.RESULT_TO_STATUS.items() if k not in ("UNSUPPORTED", "FAILED")}

HELP = """명령 (좌표는 세계 좌표 m: 원점 = 로봇 출발점, +x = 처음 바라본 방향. 끝에 @T를 붙이면 시뮬레이션 시각 T에, @+S면 지금부터 S초 뒤에 적용, 없으면 바로)
  cmd <vx> [yaw_rate]            로봇 이동 명령 (전진 m/s, 회전 rad/s)
  stop                           cmd 0 0
  rut <x> [width] [depth]        x 위치에 가로지르는 바퀴 자국 (기본 폭 0.25, 깊이 0.05, 평평한 바닥)
  ridge <x> [width] [height]     x 위치에 가로지르는 턱 (과속방지턱 모양, 기본 폭 0.4, 높이 0.05)
  bump <x> <y> [height] [radius] 한 점 둔덕 (기본 높이 0.05, 지름 0.4)
  patch <JSON>                   지형 패치 그대로 (시나리오 patches 형식)
  ahead bump <앞> [왼쪽] [height] [radius]   로봇 기준 위치에 둔덕 (적용 시점의 로봇 위치를 예측해 세계 좌표로 보냄)
  ahead rut <앞> [width] [depth]           로봇 정면 <앞> m에 진행 방향을 가로지르는 바퀴 자국
  ahead ridge <앞> [width] [height]        로봇 정면 <앞> m에 진행 방향을 가로지르는 턱
  fault lidar <초> [센서]         LiDAR 점군이 알고리즘에 오지 않음 (초 자리에 - 를 쓰면 clear까지)
  fault link <초> [damp]         제어 링크 두절 (로봇은 마지막 명령 유지, damp면 감쇠 모드로 주저앉음)
  fault imu <초> [gyro=gx,gy,gz] [att=롤,피치,방향]   IMU 각속도 편향(rad/s), 자세 출력 오프셋(도). 기본 방향 각속도 0.05
  fault battery <초> [비율]      모터 토크 한계를 비율로 줄임 (기본 0.6)
  clear <lidar|link|imu|battery> 고장 해제
  spawn [속도]                   HMMWV 투입 (Chrono 시나리오에 선언한 경로로 바로 출발, 기본 속도는 시나리오 값)
  spawn ahead [간격] [속도]      차가 로봇 앞 (간격, 기본 2.5) m 지점을 먼저 지나가도록 시뮬레이터가 출발 시각을 맞춤
  despawn                        HMMWV 제거 (제동하고 숨김)
  spawn <차 이름>                 별도 프로세스 차 등장 (시나리오 vehicles.cars에 start_when: console로 둔 차. 숨어 있다가 나타나 출발)
  remove <차 이름>                별도 프로세스 차 퇴장 (제동하고 숨김)
  drone on / drone off           촬영 드론 등장 / 퇴장 (시나리오 drone)
  soil <hard|firm|soft|mud>      흙 상태 (Chrono SCM, 무른 흙 foot_soil이면 로봇 발의 기본 흙도. 지역 흙은 그대로)
  shoe on / shoe off             로봇 설피 신기 / 벗기 (시나리오 foot_soil.shoe가 있을 때, @T 가능)
  cliff off / cliff on           로봇 절벽 감시 끄기 / 켜기 (--cliff-guard 실행. 끄면 절벽 앞에서도 멈추지 않는다, @T 가능)
  freeze / resume                일시정지 / 재개 (freeze는 @T 가능)
  end                            시험 종료 (기록·MOP 저장, @T 가능)
  release / take                 제어권 내놓기 (관찰 콘솔이 됨) / 다시 받기
  status                         마지막 주기 보고
  watch                          주기 보고 계속 표시 켜기/끄기
  help / quit
스크립트 (--script 파일): 한 줄에 명령 하나. # 뒤는 주석, sleep <초>는 그만큼 기다림 (벽시계). 각 명령은 적용될 때까지 기다린다 (@T면 T까지)"""


class Console:
    def __init__(self, sim_addr, entity=P.CONSOLE_ENTITY, exercise_id=P.EXERCISE_ID, out=print, key=None):
        """key: 인증 공유 키 (bytes). 있으면 보내는 PDU에 서명하고 받은 PDU의 서명을 확인한다 (아니면 버림)."""
        self.entity, self.exercise_id, self.out = entity, exercise_id, out
        self.signer = auth.Signer(key) if key else None
        self.verifier = auth.Verifier(key) if key else None
        self.has_control, self.auth_drops = False, 0
        self.ended = None             # 시뮬레이터가 알린 시험 종료 정보
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.connect(sim_addr)          # 시뮬레이터에서 온 패킷만 받는다
        self.sock.settimeout(0.1)
        self.next_id = int(time.time() * 10) % 1_000_000_000      # 시각 기반 시작값: 다시 켜도 옛 번호와 잘 안 겹친다
        self.reqs, self.lock = {}, threading.Lock()
        self.report, self.report_rx, self.next_watch = None, None, 0.0
        self.watch, self.running = False, True
        self.connected, self.hb_seq, self.next_hb, self.link_state = False, 0, 0.0, "OK"
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def close(self):
        self.running = False
        self.thread.join(timeout=1)
        self.sock.close()

    # ---- 요청 ----
    def request(self, type_, body=None):
        with self.lock:
            req_id, self.next_id = self.next_id, self.next_id + 1
            pdu = E.ActionRequestR(self.exercise_id, self.entity, P.SIM_ENTITY, req_id, P.payload(type_, body))
            raw = E.encode(pdu)
            if self.signer:                              # 서명한 바이트를 그대로 재전송한다 (시뮬레이터가 같은 패킷으로 알아봄)
                raw = self.signer.sign(raw)
            now = time.monotonic()
            self.reqs[req_id] = {"type": type_, "raw": raw, "sent": now, "tries": 1, "last_rx": None, "created": now,
                                 "status": None, "body": None, "final": threading.Event(), "deadline": now + FINAL_TIMEOUT}
        self.sock.send(raw)
        return req_id

    def wait(self, req_id, timeout=60.0):
        """최종 응답 (결과 이름, body). 포기했으면 (None, 사유)."""
        r = self.reqs[req_id]
        r["final"].wait(timeout)
        return r["status"], r["body"]

    def call(self, type_, body=None, timeout=60.0):
        return self.wait(self.request(type_, body), timeout)

    # ---- 수신, 재전송 ----
    def _loop(self):
        while self.running:
            try:
                self._handle(self.sock.recv(E.MAX_PDU_SIZE))
            except socket.timeout:
                pass
            except ConnectionRefusedError:      # 시뮬레이터가 아직 안 떴거나 끝남 (재전송으로 처리)
                time.sleep(0.1)
            except E.DecodeError:
                pass
            self._timers()
            self._link()

    def _link(self):
        """heartbeat 송신 (1 s)과 시뮬레이터 보고 끊김 판정 (STALE 3 s, LOST 5 s). 시험이 끝났으면 하지 않는다."""
        if not self.connected or self.ended is not None:
            return
        now = time.monotonic()
        if now >= self.next_hb:
            self.next_hb, self.hb_seq = now + P.HEARTBEAT_S, self.hb_seq + 1
            hb = E.encode(E.DataPdu(self.exercise_id, self.entity, P.SIM_ENTITY,
                                    P.payload(P.HEARTBEAT, {"seq": self.hb_seq, "link_state": self.link_state})))
            try:
                self.sock.send(self.signer.sign(hb) if self.signer else hb)
            except ConnectionRefusedError:
                pass
        silent = now - (self.report_rx or now)
        state = "LOST" if silent > P.CONSOLE_LOST_S else "STALE" if silent > P.CONSOLE_STALE_S else "OK"
        if state != self.link_state:
            self.link_state = state
            self.out({"OK": "  링크 정상", "STALE": f"  정보 갱신 안 됨 ({silent:.0f} s)",
                      "LOST": f"  통신 두절 ({silent:.0f} s): 시뮬레이터가 단절 시 동작을 실행했을 수 있음"}[state])

    def _handle(self, data):
        if self.verifier:
            try:
                data = self.verifier.verify(data)
            except auth.AuthError as e:
                self.auth_drops += 1
                if self.auth_drops in (1, 10, 100):
                    self.out(f"  인증 실패로 버림 ({self.auth_drops}번째): {e}")
                return
        pdu = E.decode(data)
        if pdu is None or pdu.exercise_id != self.exercise_id or not pdu.receiving.matches(self.entity):
            return
        if isinstance(pdu, E.DataPdu):
            if pdu.payload.type == P.REPORT and pdu.payload.body.get("ended"):
                if self.ended is None:
                    self.ended = e = pdu.payload.body["ended"]
                    why = {"stopped": "end 명령", "fell": "넘어짐", "interrupted": "시뮬레이터에서 중단",
                           "duration": "시나리오 시간 끝"}.get(e["reason"], e["reason"])
                    self.out(f"  시험이 끝났다 ({why}, t={e['sim_time_s']:.2f} s, 전진 {e['forward_x_m']:.2f} m). "
                             f"기록: {e['run']}. quit로 콘솔을 끝낸다")
                return
            if pdu.payload.type == P.REPORT:
                self.report, self.report_rx = pdu.payload.body, time.monotonic()
                owner = self.report.get("control_owner", str(self.entity))
                if self.has_control and owner != str(self.entity):
                    self.has_control = False
                    self.out(f"  제어권이 풀렸다 (지금 제어: {owner or '없음'}). 다시 받으려면 take")
                self._cliff_notice(self.report)
                self._soil_notice(self.report)
                if self.watch and self.report_rx >= self.next_watch:      # 보고는 0.2 s마다, 표시는 1 s마다
                    self.next_watch = self.report_rx + 1.0
                    self.out(self.format_report())
            return
        if not isinstance(pdu, E.ActionResponseR):
            return
        with self.lock:
            r = self.reqs.get(pdu.request_id)
            if r is None or r["final"].is_set():
                return                          # 모르는 번호, 이미 끝낸 요청의 늦은 응답
            r["last_rx"] = time.monotonic()
            body = pdu.payload.body
            result = body.get("result", RESULT_NAMES.get(pdu.request_status, str(pdu.request_status)))
            if result == r["status"]:
                return                          # 같은 상태의 중복 응답
            r["status"], r["body"] = result, body
            if result == "ACCEPTED" and "scheduled_t" in body:   # 먼 시각에 적용할 이벤트는 그만큼 더 기다린다
                r["deadline"] = time.monotonic() + FINAL_TIMEOUT + max(0.0, body["scheduled_t"] - body.get("t_sim", 0.0))
            final = pdu.request_status in E.FINAL_STATUSES
            if r["type"] == P.CONNECT and result == "COMPLETED":
                self.connected, self.report_rx = True, time.monotonic()
                self.has_control = body.get("role") == "control"
            if r["type"] == P.RELEASE_CONTROL and result == "COMPLETED":
                self.has_control = False
        self.out(f"  [{pdu.request_id}] {r['type']}: {self.format_result(result, body)}")
        if final:
            r["final"].set()

    def _timers(self):
        now, resend, give_up = time.monotonic(), [], []
        with self.lock:
            for req_id, r in self.reqs.items():
                if r["final"].is_set():
                    continue
                if r["status"] is None:         # 아직 응답 없음: 재전송, 3번 넘으면 포기
                    if now - r["sent"] > RESPONSE_TIMEOUT:
                        if r["tries"] > RETRIES:
                            give_up.append((req_id, "응답 없음"))
                        else:
                            r["tries"] += 1; r["sent"] = now; resend.append(r["raw"])
                elif self.report and self.report.get("frozen"):   # 일시정지 중: 시뮬레이션 시각이 멈춰 있으니 기다린다
                    r["deadline"] = max(r["deadline"], now + FINAL_TIMEOUT)
                elif now > r["deadline"]:
                    give_up.append((req_id, "최종 응답 시간 초과"))
                elif now - max(r["last_rx"], r["sent"]) > POLL_S:   # Pending 뒤 조용함: 같은 Request ID로 상태 재질의
                    r["sent"] = now; resend.append(r["raw"])
        for raw in resend:
            try:
                self.sock.send(raw)
            except ConnectionRefusedError:
                pass
        for req_id, why in give_up:
            r = self.reqs[req_id]
            r["status"], r["body"] = None, {"reason": why}
            self.out(f"  [{req_id}] {r['type']}: 포기 ({why})")
            r["final"].set()

    def predict_pose(self, t_apply=None):
        """시뮬레이션 시각 t_apply(없으면 지금)의 로봇 위치 예측 (x, y, yaw). 마지막 보고에서 명령 속도로 원호를 따라 간다.
        실시간 실행 가정 (지금 시각 = 보고 시각 + 받은 뒤 지난 벽시계 시간). 실제 속도가 명령보다 느리면 그만큼 앞에 놓인다."""
        r = self.report
        if r is None:
            raise ValueError("상태 보고를 아직 못 받았다 (잠시 뒤 다시)")
        x, y, yaw = r["robot"]["x"], r["robot"]["y"], math.radians(r["robot"]["yaw_deg"])
        v, w = r["command"]["vx"], r["command"]["yaw_rate"]
        t = t_apply if t_apply is not None else r["t_sim"] + (time.monotonic() - self.report_rx)
        dt = max(0.0, t - r["t_sim"])
        if abs(w) < 1e-6:
            return x + v * dt * math.cos(yaw), y + v * dt * math.sin(yaw), yaw
        return (x + v / w * (math.sin(yaw + w * dt) - math.sin(yaw)), y - v / w * (math.cos(yaw + w * dt) - math.cos(yaw)),
                yaw + w * dt)

    # ---- 표시 ----
    @staticmethod
    def format_result(result, body):
        if result == "ACCEPTED" and body.get("timing") == "cross_ahead":
            return f"접수, 로봇 앞을 지나가도록 t={body['scheduled_t']:.2f}쯤 출발 예정 ({body.get('detail', '')})"
        if result == "ACCEPTED":
            note = "  ※ 일시정지 중: resume 하면 적용" if body.get("frozen") else ""
            return f"접수, t={body['scheduled_t']:.2f}에 적용 예정 (지금 t={body['t_sim']:.2f}){note}"
        if result == "COMPLETED":
            if "applied_t" in body:
                text = f"적용 완료 t={body['applied_t']:.2f}"
                if "robot_rel" in body:
                    fwd, left = body["robot_rel"]
                    side = f"왼쪽 {left:.2f} m" if left >= 0 else f"오른쪽 {-left:.2f} m"
                    text += f" (로봇 기준 {'앞' if fwd >= 0 else '뒤'} {abs(fwd):.2f} m, {side})"
                    if fwd < -0.3:
                        text += "  ※ 로봇이 이미 지나간 곳"
                return text
            if "scenario" in body:
                role = {"control": "제어", "observe": "관찰"}.get(body.get("role"), body.get("role"))
                return (f"접속 완료 ({role}{', 인증' if body.get('auth') else ''}): 시나리오 {body['scenario']}, "
                        f"t={body['t_sim']:.2f}/{body['duration']} s, 지금 제어: {body.get('control_owner') or '없음'}")
            if body.get("role") == "observe":
                return "제어권을 내놓았다 (관찰)"
        return f"{result} {body.get('reason_code', '')} {body.get('detail', '')}".rstrip()

    def _soil_notice(self, r):
        """무른 흙 경고·멈춤이 바뀌면 watch와 상관없이 바로 알린다."""
        sm = r.get("soil_monitor") or {}
        state = (bool(sm.get("alert")), bool(sm.get("holding")))
        prev = getattr(self, "_soil_state", (False, False))
        if state == prev:
            return
        self._soil_state = state
        t = r.get("t_sim", 0.0)
        depth = "" if sm.get("sink_cm") is None else f" (발 {sm['sink_cm']:.1f} cm 빠짐)"
        shoe = sm.get("shoe")                         # None: 설피 없는 시나리오
        if state[1] and not prev[1]:
            self.out(f"  [경고 t={t:.1f}] 무른 흙{depth}! 멈춰 섰다. "
                     + ("shoe on 뒤 cmd 0.3으로 다시 출발 (그냥 가려면 cmd만)" if shoe is False else "cmd로 다시 출발"))
        elif state[0] and not prev[0]:
            self.out(f"  [경고 t={t:.1f}] 무른 흙{depth}!" + (" 설피를 신으려면 shoe on" if shoe is False else ""))
        if prev[1] and not state[1]:
            self.out(f"  [알림 t={t:.1f}] 다시 걷는다")
        if prev[0] and not state[0]:
            self.out(f"  [알림 t={t:.1f}] 무른 흙 경고 해제{depth}")

    def _cliff_notice(self, r):
        """절벽 감시 상태가 바뀌면 watch와 상관없이 바로 알린다 (경고 / 멈춤 / 해제)."""
        cg = r.get("cliff_guard") or {}
        state = ("off" if cg.get("enabled") is False else "stop" if cg.get("stop") else "warn" if cg.get("warn") else None) if cg else None
        prev = getattr(self, "_cliff_state", None)
        if state == prev:
            return
        self._cliff_state = state
        t = r.get("t_sim", 0.0)
        kind = "낭떠러지" if cg.get("kind") == "drop" else "땅 끝"
        dist = "" if cg.get("dist") is None else f" {cg['dist']:.2f} m"
        if state == "off":
            self.out(f"  [주의 t={t:.1f}] 절벽 감시가 꺼졌다. 절벽 앞에서도 멈추지 않는다 (다시 켜기: cliff on)")
        elif prev == "off":
            self.out(f"  [알림 t={t:.1f}] 절벽 감시를 다시 켰다")
        if state == "warn":
            self.out(f"  [경고 t={t:.1f}] 앞{dist}에 절벽 ({kind})! 더 가면 멈춘다")
        elif state == "stop":
            self.out(f"  [경고 t={t:.1f}] 절벽 ({kind}) 앞{dist}에서 멈췄다. 앞으로는 못 간다: cmd -0.2 (뒤로) 또는 cmd 0 0.5 (돌기)")
        elif prev in ("warn", "stop") and state != "off":           # 꺼서 풀린 것은 위 [주의]로 알렸다
            self.out(f"  [알림 t={t:.1f}] 절벽 경고 해제: 앞으로 갈 수 있다")

    def format_report(self):
        r = self.report
        if r is None:
            return "  주기 보고 없음 (접속 전이거나 시뮬레이터가 멈춤)"
        rb, c = r["robot"], r["command"]
        text = (f"  t={r['t_sim']:.1f}/{r['duration']} s  로봇 x={rb['x']:.2f} y={rb['y']:.2f} 방향 {rb['yaw_deg']:.0f}°  "
                f"명령 vx={c['vx']:.2f} yaw={c['yaw_rate']:.2f}  마지막 이벤트: {r['last_event']}")
        faults = r.get("faults") or {}
        if faults:
            text += "  고장: " + ", ".join(n + ("" if left is None else f"({left:.1f} s)") for n, left in faults.items())
        for v in r.get("vehicles") or []:
            if "name" in v:                                   # 별도 프로세스 차: 이름, 상태 (hidden / waiting / active / removed)
                text += f"  {v['name']}:{v['state']}" + (f" x={v['x']:.1f} y={v['y']:.1f}" if v["state"] == "active" else "")
            else:
                text += f"  {v['type']} x={v['x']:.1f} y={v['y']:.1f} {v['speed']:.1f} m/s"
        sm = r.get("soil_monitor")                    # 로봇이 알아챈 무른 흙
        if sm and sm.get("sink_cm") is not None:
            shoe = "" if sm.get("shoe") is None else (" 설피 신음" if sm["shoe"] else " 설피 벗음")
            text += (f"  무른 흙! 발 {sm['sink_cm']:.1f} cm 빠짐 (shoe on?)" if sm["alert"] and not sm.get("shoe")
                     else f"  발 침하 {sm['sink_cm']:.1f} cm") + shoe
            if sm.get("holding"):
                text += "  [무른 흙에서 멈춤: shoe on 뒤 cmd로 다시 출발]"
        cg = r.get("cliff_guard")                     # 로봇이 본 절벽
        if cg and cg.get("enabled") is False:
            text += "  [절벽 감시 꺼짐]" + ("" if cg.get("dist") is None else f" (앞 {cg['dist']:.2f} m 절벽)")
        elif cg and cg.get("warn"):
            kind = "낭떠러지" if cg.get("kind") == "drop" else "땅 끝"
            text += f"  절벽! 앞 {cg['dist']:.2f} m ({kind})" + ("  [앞으로 못 감: 뒤로 가거나 돌기]" if cg.get("stop") else "")
        dr = r.get("drone")
        if dr:
            text += f"  drone:{dr['state']}" + (f" x={dr['x']:.1f} y={dr['y']:.1f} z={dr['z']:.1f}" if dr["state"] == "on" else "")
        if r.get("frozen"):
            text += "  [일시정지]"
        if r.get("control_owner") is None:
            text += "  [제어 콘솔 없음]"
        if r.get("comm_state", "OK") != "OK":
            text += f"  [시뮬레이터 쪽 링크 {r['comm_state']}]"
        return text


FAULT_ALIASES = {"lidar": "lidar_blackout", "link": "link_loss", "imu": "imu_bias", "battery": "battery_low"}


def parse_command(line, pose=None, now=None):
    """콘솔 한 줄 -> (메시지 종류, body). 표시만 하는 명령이면 (이름, None).
    pose: ahead 명령용 로봇 위치 예측 함수 (t_apply -> x, y, yaw). Console.predict_pose
    now: @+S (지금부터 S초 뒤)용 지금 시뮬레이션 시각 함수 (마지막 주기 보고)"""
    line, t_apply = line.strip(), None
    m = re.search(r"\s@(\S+)$", line)
    if m:
        v, line = m.group(1), line[:m.start()].rstrip()
        if v.startswith("+"):
            if now is None or now() is None:
                raise ValueError("@+S는 주기 보고를 받은 뒤에 쓸 수 있다 (접속 후)")
            t_apply = round(now() + float(v[1:]), 3)
        else:
            t_apply = float(v)
    if not line:
        return None, None
    op, _, rest = line.partition(" ")
    a = rest.split()
    if op in ("status", "watch", "help", "quit", "exit"):
        return op, None
    if op == "release":
        return P.RELEASE_CONTROL, {}
    if op == "take":
        return P.CONNECT, {"role": "control"}
    if op == "cmd":
        body = {"vx": float(a[0]), "yaw_rate": float(a[1]) if len(a) > 1 else 0.0}
        kind = P.SET_COMMAND
    elif op == "stop":
        body, kind = {"vx": 0.0, "yaw_rate": 0.0}, P.SET_COMMAND
    elif op == "rut":
        x = float(a[0])
        body = {"patch": {"kind": "rut", "start": [x, -50.0], "end": [x, 50.0], "width": float(a[1]) if len(a) > 1 else 0.25,
                          "depth": float(a[2]) if len(a) > 2 else 0.05, "profile": "box"}}
        kind = P.ADD_PATCH
    elif op == "ridge":                             # 솟은 턱 = 깊이가 음수인 완만한(cosine) 홈
        x = float(a[0])
        body = {"patch": {"kind": "rut", "start": [x, -50.0], "end": [x, 50.0], "width": float(a[1]) if len(a) > 1 else 0.4,
                          "depth": -(float(a[2]) if len(a) > 2 else 0.05), "profile": "cosine"}}
        kind = P.ADD_PATCH
    elif op == "bump":
        body = {"patch": {"kind": "bump", "center": [float(a[0]), float(a[1])], "height": float(a[2]) if len(a) > 2 else 0.05,
                          "radius": float(a[3]) if len(a) > 3 else 0.4}}
        kind = P.ADD_PATCH
    elif op == "patch":
        body, kind = {"patch": json.loads(rest)}, P.ADD_PATCH
    elif op == "fault":
        name = FAULT_ALIASES.get(a[0], a[0])
        dur = None if a[1] == "-" else float(a[1])
        opts = a[2:]
        params = {}
        if name == "lidar_blackout" and opts:
            params["sensor"] = opts[0]
        elif name == "link_loss" and opts:
            params["robot_behavior"] = "damp" if opts[0] == "damp" else opts[0]
        elif name == "imu_bias":
            params = {"gyro_bias": [0.0, 0.0, 0.05], "attitude_offset_deg": [0.0, 0.0, 0.0]}
            for o in opts:
                key, _, val = o.partition("=")
                vals = [float(v) for v in val.split(",")]
                if key == "gyro":
                    params["gyro_bias"] = vals
                elif key == "att":
                    params["attitude_offset_deg"] = vals
                    if "gyro=" not in rest:
                        params["gyro_bias"] = [0.0, 0.0, 0.0]
                else:
                    raise ValueError(f"imu 옵션은 gyro=, att= : {o}")
        elif name == "battery_low" and opts:
            params["torque_scale"] = float(opts[0])
        body, kind = {"fault": name, "duration": dur, "params": params}, P.INJECT_FAULT
    elif op == "clear":
        body, kind = {"fault": FAULT_ALIASES.get(a[0], a[0])}, P.CLEAR_FAULT
    elif op == "spawn" and a and a[0] != "ahead" and not re.fullmatch(r"[0-9.]+", a[0]):
        body, kind = {"entity_type": "HMMWV", "name": a[0]}, P.CREATE_ENTITY     # 별도 프로세스 차 (vehicles)
    elif op == "remove":
        body, kind = {"entity_type": "HMMWV", "name": a[0]}, P.REMOVE_ENTITY
    elif op == "drone":
        if not a or a[0] not in ("on", "off"):
            raise ValueError("drone on 또는 drone off")
        body, kind = {"entity_type": "DRONE"}, (P.CREATE_ENTITY if a[0] == "on" else P.REMOVE_ENTITY)
    elif op == "spawn":
        if a and a[0] == "ahead":
            body = {"entity_type": "HMMWV", "cross_ahead": float(a[1]) if len(a) > 1 else 2.5,
                    **({"speed": float(a[2])} if len(a) > 2 else {})}
        else:
            body = {"entity_type": "HMMWV", **({"speed": float(a[0])} if a else {})}
        kind = P.CREATE_ENTITY
    elif op == "despawn":
        body, kind = {"entity_type": "HMMWV"}, P.REMOVE_ENTITY
    elif op == "soil":
        body, kind = {"preset": a[0]}, P.SET_SOIL
    elif op == "shoe":
        if not a or a[0] not in ("on", "off"):
            raise ValueError("shoe on 또는 shoe off")
        body, kind = {"worn": a[0] == "on"}, P.SET_SHOE
    elif op == "cliff":
        if not a or a[0] not in ("on", "off"):
            raise ValueError("cliff on 또는 cliff off")
        body, kind = {"on": a[0] == "on"}, P.SET_CLIFF_GUARD
    elif op in ("freeze", "resume", "end"):
        body, kind = {}, {"freeze": P.FREEZE, "resume": P.RESUME, "end": P.STOP}[op]
    elif op == "ahead":
        if pose is None:
            raise ValueError("ahead는 콘솔 접속 후에만 쓸 수 있다")
        sub, fwd = a[0], float(a[1])
        x, y, yaw = pose(t_apply)
        c, s_ = math.cos(yaw), math.sin(yaw)
        if sub == "bump":
            left = float(a[2]) if len(a) > 2 else 0.0
            body = {"patch": {"kind": "bump", "center": [round(x + fwd * c - left * s_, 3), round(y + fwd * s_ + left * c, 3)],
                              "height": float(a[3]) if len(a) > 3 else 0.05, "radius": float(a[4]) if len(a) > 4 else 0.4}}
        elif sub in ("rut", "ridge"):               # 진행 방향에 수직인 선 (양쪽 50 m). ridge는 깊이가 음수인 완만한 홈
            px, py = x + fwd * c, y + fwd * s_
            ridge = sub == "ridge"
            body = {"patch": {"kind": "rut", "start": [round(px + 50 * s_, 3), round(py - 50 * c, 3)],
                              "end": [round(px - 50 * s_, 3), round(py + 50 * c, 3)],
                              "width": float(a[2]) if len(a) > 2 else (0.4 if ridge else 0.25),
                              "depth": (-1 if ridge else 1) * (float(a[3]) if len(a) > 3 else 0.05),
                              "profile": "cosine" if ridge else "box"}}
        else:
            raise ValueError("ahead 다음은 bump, rut, ridge")
        kind = P.ADD_PATCH
    else:
        raise ValueError(f"모르는 명령: {op} (help)")
    if t_apply is not None:
        body["t_apply"] = t_apply
    return kind, body


def main():
    ap = argparse.ArgumentParser(description="DIS 시나리오 콘솔")
    ap.add_argument("--sim", default=f"127.0.0.1:{P.DEFAULT_PORT}", help="시뮬레이터 주소 host:port")
    ap.add_argument("--entity", default=str(P.CONSOLE_ENTITY), help="콘솔 Entity ID site/app/entity")
    ap.add_argument("--exercise", type=int, default=P.EXERCISE_ID)
    ap.add_argument("--send", action="append", metavar="CMD", help="이 명령들을 차례로 보내고(각각 완료까지) 끝낸다")
    ap.add_argument("--script", metavar="FILE", help="스크립트 파일의 명령을 차례로 보내고 끝낸다 (한 줄에 명령 하나, # 주석, sleep <초>)")
    ap.add_argument("--observe", action="store_true", help="관찰만 (주기 보고를 받고 명령은 못 함). 제어권은 다른 콘솔에")
    ap.add_argument("--key", metavar="FILE", help="인증 공유 키 파일 (시뮬레이터 --dis-key와 같은 파일)")
    args = ap.parse_args()
    host, port = args.sim.rsplit(":", 1)
    con = Console((host, int(port)), E.EntityId.parse(args.entity), args.exercise,
                  key=auth.load_key(args.key) if args.key else None)
    try:
        print(f"시뮬레이터 {args.sim}에 접속...")
        status, _ = con.call(P.CONNECT, {"role": "observe" if args.observe else "control"})
        if status != "COMPLETED":
            if status is None and not args.key:
                print("  응답 없음: 시뮬레이터가 꺼져 있거나 인증을 쓰는 중일 수 있다 (--key)")
            sys.exit(1)
        lines = args.send
        if args.script:                                   # 스크립트 파일: 한 줄에 명령 하나 (# 주석, 빈 줄 무시)
            lines = (lines or []) + [ln.split("#", 1)[0].strip() for ln in Path(args.script).read_text().splitlines()]
            lines = [ln for ln in lines if ln]
        if lines is None:
            print(HELP)
            try:
                import readline  # noqa: F401  (명령 이력, 화살표 키)
            except ImportError:
                pass
        while True:
            if lines is None:
                try:
                    line = input("dis> ")
                except EOFError:
                    break
            elif lines:
                line = lines.pop(0)
                print(f"dis> {line}")
            else:
                break
            if line.split()[:1] == ["sleep"]:                # 스크립트: 벽시계로 기다리기
                time.sleep(float(line.split()[1]))
                continue
            try:
                kind, body = parse_command(line, con.predict_pose, lambda: (con.report or {}).get("t_sim"))
            except (ValueError, IndexError, json.JSONDecodeError) as e:
                print(f"  {e}")
                continue
            if kind is None:
                continue
            if kind in ("quit", "exit"):
                break
            if kind == "help":
                print(HELP)
            elif kind == "status":
                print(con.format_report())
            elif kind == "watch":
                con.watch = not con.watch
                print(f"  주기 보고 표시 {'켬' if con.watch else '끔'}")
            elif con.ended is not None:
                print("  시험이 이미 끝났다. 새로 하려면 시뮬레이터를 다시 띄운다")
            elif lines is not None:
                con.call(kind, body)               # 스크립트: 완료까지 기다린다
            else:
                con.request(kind, body)            # 대화형: 결과는 받는 대로 표시
    except KeyboardInterrupt:
        print()
    finally:
        if con.has_control and con.ended is None:    # 끝낼 때 제어권을 내놓는다 (다른 콘솔이 바로 받을 수 있게)
            con.call(P.RELEASE_CONTROL, timeout=3.0)
        con.close()


if __name__ == "__main__":
    main()
