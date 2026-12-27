"""보행 알고리즘 ROS2 노드 (별도 프로세스, 실제 탑재 소프트웨어 형태).

    python -m control.ros_node [--policy card.yaml] [--scenario scenarios/x.yaml]   (sim.runner --controller-node가 실행)
    python -m control.ros_node              다른 PC: --scenario가 없으면 시뮬레이터가 내는 /robot/brain_config를 받아 쓴다
                                            (지형 인지 상태 발행도 시뮬레이터에 렌더러가 켜졌는지로 정한다)

  입력  /robot/low_state (go2_rt_msgs/LowState: 로봇 상태. --ros-msg json이면 std_msgs/String JSON, control/robot_msgs.py)
        /cmd_vel (geometry_msgs/Twist: 운용자 이동 명령, 받는 즉시 적용 - 원격 조종 도구용)
        /cmd_vel_stamped (geometry_msgs/TwistStamped: 시각을 붙인 이동 명령, 그 시각 이후 첫 로봇 상태부터 적용 - 시나리오 이벤트용.
                          토픽 간 도착 순서와 무관하게 같은 프로세스 실행과 같은 결과가 나온다)
        /sensors/<이름>/points (sensor_msgs/PointCloud2, 센서 좌표: 지형 인지 트롯일 때만. TF의 센서 자세는 쓰지 않는다)
        /robot/brain_config (std_msgs/String JSON, --scenario가 없을 때 시작 전에 한 번: controller 절, 정책, 메시지 형식)
  출력  /robot/low_cmd   (go2_rt_msgs/LowCmd: 관절 명령), /control/estimate (go2_rt_msgs/Estimate: 상태 추정, 진단용)

로봇 상태가 올 때마다 한 번 계산해 명령을 낸다. 시뮬레이터(sim/)를 모른다.
"""
import argparse
import json
import time
from pathlib import Path

import numpy as np
import rclpy
import rclpy.executors
import yaml
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from .node import ControllerNode
from .robot_msgs import Codec, set_mode

ROOT = Path(__file__).resolve().parent.parent


def msg_stamp(t):
    from builtin_interfaces.msg import Time
    s = Time()
    s.sec, s.nanosec = int(t), int(round((t - int(t)) * 1e9)) % 1_000_000_000
    return s


def wait_brain_config(node):
    """시뮬레이터가 낸 두뇌 설정을 기다린다 (늦게 붙어도 받는 토픽)."""
    got = []
    sub = node.create_subscription(String, "/robot/brain_config", lambda m: got.append(json.loads(m.data)),
                                   QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    next_note = 0.0
    while not got:
        if time.monotonic() >= next_note:
            node.get_logger().info("시뮬레이터의 두뇌 설정(/robot/brain_config)을 기다린다 (같은 ROS_DOMAIN_ID인지 확인)")
            next_note = time.monotonic() + 10.0
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_subscription(sub)
    return got[0]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--policy")
    ap.add_argument("--scenario", help="트롯 보행기 설정(controller 절)을 읽을 시나리오")
    ap.add_argument("--publish-perception", "--viz", action=argparse.BooleanOptionalAction, default=None,
                    help="지형 인지 상태를 화면용으로 발행 (/control/terrain_map, /control/footholds). 로봇 동작과 무관. "
                         "기본: --scenario면 끔, 시뮬레이터에서 설정을 받으면 시뮬레이터에 렌더러가 켜졌을 때 켬 (--viz는 예전 이름)")
    ap.add_argument("--ros-msg", choices=["auto", "typed", "json"],
                    help="로봇 경계 메시지 형식 (시뮬레이터와 같게. 기본: 환경변수 GO2_ROS_MSG, 없으면 auto)")
    args = ap.parse_args()
    rclpy.init()
    node = rclpy.create_node("go2_controller")
    policy, publish = args.policy, args.publish_perception
    if args.scenario:
        cfg = yaml.safe_load(Path(args.scenario).read_text()).get("controller")
    else:
        conf = wait_brain_config(node)
        cfg = conf["controller"]
        policy = policy or (conf["policy"] and str(ROOT / conf["policy"]))
        args.ros_msg = args.ros_msg or conf["ros_msg"]
        publish = conf.get("viz", False) if publish is None else publish
        node.get_logger().info(f"두뇌 설정을 받았다: 시나리오 {conf['scenario']}, 정책 {conf['policy']}, 메시지 {conf['ros_msg']}, "
                               f"시뮬레이터 렌더러 {'켬' if conf.get('viz') else '끔'}")
    set_mode(args.ros_msg)
    codec = Codec()
    spec = yaml.safe_load((ROOT / "specs/go2_control.yaml").read_text())
    lidars = yaml.safe_load((ROOT / "specs/go2_sensors.yaml").read_text())["lidars"]
    ctrl = ControllerNode(spec, cfg, policy, lidars)
    pub_cmd = node.create_publisher(codec.Cmd, "/robot/low_cmd", 10)
    pub_est = node.create_publisher(codec.Est, "/control/estimate", 10)
    # 무른 흙 알아채기 (control/soil_monitor.py) 보고: 10 Hz + 경고·멈춤이 바뀔 때 바로 (JSON 문자열, typed/json 모드와 상관없이)
    pub_soil = node.create_publisher(String, "/control/soil", 10) if ctrl.soil_monitor is not None else None
    last_soil = [None]
    # 절벽 감시 (control/cliff_guard.py) 보고: 같은 방식 (10 Hz + 경고·멈춤이 바뀔 때)
    pub_cliff = node.create_publisher(String, "/control/cliff", 10) if ctrl.cliff_guard is not None else None
    last_cliff = [None]

    viz = bool(publish) and ctrl.terrain is not None
    if viz:
        from sensor_msgs.msg import PointCloud2 as Cloud
        from visualization_msgs.msg import MarkerArray
        from .ros_viz import perception_markers
        pub_map = node.create_publisher(Cloud, "/control/terrain_map", 2)
        pub_feet = node.create_publisher(MarkerArray, "/control/footholds", 5)
    steps = [0]

    pending_cmds = []          # (적용 시각, vx, yaw_rate)
    last_out = {"t": None, "cmd": None, "est": None}   # 마지막으로 답한 상태 시각과 보낸 명령·추정 (같은 상태를 다시 받으면 다시 보낸다)

    def on_state(msg):
        ls = codec.state(msg)
        if last_out["t"] is not None and ls["t"] <= last_out["t"] + 1e-9:
            # 이미 답한 상태를 다시 받았다 (lockstep 관리 프로세스가 답을 못 받아 다시 보냄: 첫 메시지가 연결 전에 사라진 경우).
            # 걸음을 다시 계산하지 않고 (결과가 바뀌지 않게) 보낸 것을 다시 보낸다
            pub_cmd.publish(last_out["cmd"])
            pub_est.publish(last_out["est"])
            return
        while pending_cmds and pending_cmds[0][0] <= ls["t"] + 1e-6:
            tc, vx, wz = pending_cmds.pop(0)
            if vx is None:                     # 운용자 설정 (/control/setting)
                ctrl.apply_setting(*wz, t=tc)
            else:
                ctrl.set_command(vx, wz)
        cmd = ctrl.step(ls)
        cmd_msg = codec.cmd_msg(cmd)
        pub_cmd.publish(cmd_msg)
        steps[0] += 1
        if viz and steps[0] % 5 == 0:            # 명령을 보낸 뒤에 (명령 지연에 영향 없게). 디딜 곳 10 Hz, 지도 2 Hz
            snap = ctrl.perception_snapshot()
            if snap:
                cloud, feet = perception_markers(snap, msg_stamp(cmd["t"]))
                pub_feet.publish(feet)
                if steps[0] % 25 == 0:
                    pub_map.publish(cloud)
        if pub_soil is not None:
            r = ctrl.soil_monitor.report(cmd["t"])
            flags = (r["alert"], r["holding"])
            if steps[0] % 5 == 0 or flags != last_soil[0]:
                pub_soil.publish(String(data=json.dumps(r)))
                last_soil[0] = flags
        if pub_cliff is not None:
            r = ctrl.cliff_guard.report(cmd["t"])
            flags = (r["warn"], r["stop"])
            if steps[0] % 5 == 0 or flags != last_cliff[0]:
                pub_cliff.publish(String(data=json.dumps(r)))
                last_cliff[0] = flags
        e = ctrl.est
        est_msg = codec.est_msg({"t": cmd["t"], "v_body": e.v_body.tolist(), "yaw": e.yaw, "roll": e.roll,
                                 "pitch": e.pitch, "contacts": e.contacts.tolist(), "pos": e.pos.tolist(),
                                 "cmd": ctrl.clock.cmd_f.tolist()})
        pub_est.publish(est_msg)
        last_out.update(t=ls["t"], cmd=cmd_msg, est=est_msg)

    def on_cmd_vel(msg):
        ctrl.set_command(msg.linear.x, msg.angular.z)

    node.create_subscription(codec.State, "/robot/low_state", on_state, 10)
    node.create_subscription(Twist, "/cmd_vel", on_cmd_vel, 10)

    def on_cmd_vel_stamped(msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        pending_cmds.append((t, msg.twist.linear.x, msg.twist.angular.z))
        pending_cmds.sort(key=lambda c: c[0])
    node.create_subscription(TwistStamped, "/cmd_vel_stamped", on_cmd_vel_stamped, 10)

    def on_setting(msg):                       # 운용자 설정 {"t", "name", "value"} (JSON): 그 시각 이후 첫 로봇 상태부터 (이동 명령과 같다)
        r = json.loads(msg.data)
        pending_cmds.append((float(r["t"]), None, (r["name"], r["value"])))
        pending_cmds.sort(key=lambda c: c[0])
    node.create_subscription(String, "/control/setting", on_setting, 10)
    if ctrl.sensor:
        def on_points(msg):
            pts = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(-1, msg.point_step)
            xyz = np.ascontiguousarray(pts[:, :12]).view("<f4").reshape(-1, 3)    # x, y, z 가 앞 12바이트 (ros_msgs 규약)
            ctrl.on_scan(ctrl.sensor, msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, xyz)
        node.create_subscription(PointCloud2, f"/sensors/{ctrl.sensor}/points", on_points, 5)
    node.get_logger().info(f"controller {ctrl.desc} ready (robot messages: {codec.mode})")
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):   # Ctrl+C / 종료 신호
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
