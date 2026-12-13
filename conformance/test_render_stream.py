"""중립 렌더 스트림 계약 시험 (docs/render_interface.md).

    python conformance/test_render_stream.py

렌더러는 스트림만 보고 장면을 그린다. 그래서 "스트림만으로 재구성한 장면 = 시뮬레이터가 계산한 장면"이어야 한다.
1. 렌더러 패키지(viz/)가 물리 시뮬레이션(sim/)에 의존하지 않는다. RViz 쪽은 MuJoCo도 쓰지 않고,
   MuJoCo 렌더러 어댑터는 MuJoCo를 그리기 라이브러리로만 쓴다
2. 외형: 매니페스트 + 바디 포즈(TF와 같은 x,y,z,w)로 놓은 메쉬 정점 = MuJoCo의 월드 geom 정점
3. 지형: 높이 패치를 차례로 적용한 격자 = 물리엔진에 반영된 지형 (실행 중 변형 포함)
4. 상태/매니페스트가 JSON으로 왕복되고, RViz 어댑터가 매니페스트로 URDF를 만든다
5. MuJoCo 렌더러 어댑터: 매니페스트로 만든 그리기 전용 모델 + 포즈 = 시뮬레이터 외형, 지형도 같다
"""
import contextlib
import io
import json
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from sim.adapters import mj_quat_to_ros  # noqa: E402
from sim.runner import Simulation  # noqa: E402
from sim.stream import TerrainPatchStream, build_manifest, build_status  # noqa: E402
from viz.stream_decode import TerrainGrid, check_manifest, load_obj_vertices, quat_to_matrix  # noqa: E402

SCENARIO = ROOT / "scenarios/rough_rut.yaml"


def _roundtrip(obj):
    return json.loads(json.dumps(obj))         # 실제 전송과 같이 JSON 직렬화를 거친다


def _imported_roots(modules):
    code = (f"import sys; import {modules}; "
            "print(sorted({m.split('.')[0] for m in sys.modules} & {'mujoco', 'sim', 'cosim'}))")
    out = subprocess.run([sys.executable, "-c", code], cwd=ROOT, capture_output=True, text=True, check=True)
    return out.stdout.strip()


def test_viz_does_not_depend_on_physics():
    assert _imported_roots("viz.stream_decode, viz.rviz_adapter") == "[]", "RViz 경로가 MuJoCo/sim을 불러옴"
    assert _imported_roots("viz.godot_bridge") == "[]", "Godot 중계기가 MuJoCo/sim을 불러옴"
    assert _imported_roots("viz.mujoco_adapter") == "['mujoco']", "MuJoCo 렌더러가 물리 시뮬레이션(sim/)을 불러옴"


def test_visuals_reconstruct_simulator_geometry():
    sim = Simulation(SCENARIO)
    with contextlib.redirect_stdout(io.StringIO()):
        for _ in range(150):                    # 걷는 중의 임의 자세
            sim.step_control()
    m, d = sim.model, sim.data
    manifest = check_manifest(_roundtrip(build_manifest(m, sim.terrain)))
    body_id = {b["name"]: b["id"] for b in manifest["bodies"]}
    mesh_geoms = [g for g in range(m.ngeom) if m.geom_type[g] == 7 and m.geom_bodyid[g] != 0]   # 7 = mesh
    assert len(mesh_geoms) == len(manifest["visuals"])
    worst = 0.0
    for g, v in zip(mesh_geoms, manifest["visuals"]):
        # 렌더러가 하는 일: 바디 포즈(TF) ∘ 외형 오프셋(매니페스트)으로 OBJ 정점을 월드에 놓는다
        b = body_id[v["body"]]
        Rb, pb = quat_to_matrix(mj_quat_to_ros(d.xquat[b])), d.xpos[b]
        Rv, pv = quat_to_matrix(v["quat"]), np.array(v["pos"])
        verts = load_obj_vertices(ROOT / v["mesh"])
        rendered = (Rb @ (Rv @ verts.T + pv[:, None])).T + pb
        # 시뮬레이터 기준: MuJoCo의 월드 geom 포즈로 놓은 컴파일된 메쉬 정점
        mid = m.geom_dataid[g]
        ref = (d.geom_xmat[g].reshape(3, 3) @ m.mesh_vert[m.mesh_vertadr[mid]:][:m.mesh_vertnum[mid]].T).T + d.geom_xpos[g]
        worst = max(worst, float(np.abs(rendered - ref).max()))
    assert worst < 1e-5, f"외형 재구성 오차 {worst:.2e} m"


def test_terrain_patches_reconstruct_physics_terrain():
    sim = Simulation(SCENARIO)
    stream = TerrainPatchStream(sim.terrain)
    manifest = _roundtrip(build_manifest(sim.model, sim.terrain))
    grid = TerrainGrid(manifest["terrain"])
    grid.apply(_roundtrip(stream.full()))
    n_patches = 0
    with contextlib.redirect_stdout(io.StringIO()):
        while sim.data.time < 8.0:              # 4초에 바퀴 자국 생성 + 발 근처 보류 후 반영
            sim.step_control()
            p = stream.update()
            if p:
                grid.apply(_roundtrip(p))
                n_patches += 1
            assert np.allclose(grid.heights, sim.terrain.applied, atol=1e-6), f"t={sim.data.time:.2f}"
    assert n_patches >= 1, "바퀴 자국 패치가 나오지 않음"
    assert grid.version == sim.terrain.applied_version


def test_status_and_urdf():
    from viz.rviz_adapter import build_urdf, status_lines
    sim = Simulation(SCENARIO)
    with contextlib.redirect_stdout(io.StringIO()):
        for _ in range(100):
            sim.step_control()
    s = _roundtrip(build_status(sim, np.zeros(2), 10.0, 0))
    lines, alert = status_lines(s)
    assert lines and not alert and all(" " not in ln for ln in lines)
    manifest = _roundtrip(build_manifest(sim.model, sim.terrain))
    urdf = ET.fromstring(build_urdf(manifest))
    links = {lk.get("name") for lk in urdf.iter("link")}
    assert links == {"world"} | {b["name"] for b in manifest["bodies"]}
    for mesh in urdf.iter("mesh"):
        assert Path(mesh.get("filename").removeprefix("file://")).exists()


def test_mujoco_render_model_matches_simulator():
    import mujoco
    from viz.mujoco_adapter import apply_poses, build_render_model, write_terrain
    sim = Simulation(SCENARIO)
    with contextlib.redirect_stdout(io.StringIO()):
        for _ in range(150):
            sim.step_control()
    m0, d0 = sim.model, sim.data
    manifest = _roundtrip(build_manifest(m0, sim.terrain))
    model, mocap, hid, win = build_render_model(manifest)
    data = mujoco.MjData(model)
    poses = {b["name"]: (d0.xpos[b["id"]].tolist(), mj_quat_to_ros(d0.xquat[b["id"]]).tolist()) for b in manifest["bodies"]}
    apply_poses(model, data, mocap, poses)

    def world_verts(m, d, g):
        mid = m.geom_dataid[g]
        v = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
        return (d.geom_xmat[g].reshape(3, 3) @ v.T).T + d.geom_xpos[g]

    src = [g for g in range(m0.ngeom) if m0.geom_type[g] == 7 and m0.geom_bodyid[g] != 0]
    dst = [g for g in range(model.ngeom) if model.geom_type[g] == 7]
    assert len(src) == len(dst)
    worst = 0.0
    for gs, gd in zip(src, dst):
        a, b = world_verts(m0, d0, gs), world_verts(model, data, gd)
        # 다시 컴파일하면 정점 순서가 바뀔 수 있으므로 중심과 축별 분포로 비교
        worst = max(worst, np.abs(a.mean(0) - b.mean(0)).max(), np.abs(np.sort(a, 0) - np.sort(b, 0)).max())
    assert worst < 1e-5, f"그리기 모델 외형 오차 {worst:.2e} m"

    grid = TerrainGrid(manifest["terrain"])
    grid.apply(_roundtrip(TerrainPatchStream(sim.terrain).full()))
    write_terrain(model, hid, grid, manifest["terrain"]["z_range"], win)
    zmin, zmax = manifest["terrain"]["z_range"]
    adr = model.hfield_adr[hid]
    h = model.hfield_data[adr:adr + grid.heights.size].reshape(grid.heights.shape) * (zmax - zmin) + zmin
    assert np.allclose(h, sim.terrain.applied, atol=1e-6)


def test_mujoco_overlay_path_segments():
    import mujoco
    from viz.mujoco_adapter import MAX_PATH, draw_overlays
    scn = mujoco.MjvScene(mujoco.MjModel.from_xml_string("<mujoco><worldbody/></mujoco>"), maxgeom=10000)
    status = {"feet": {"FL": {"pos": [0, 0, 0], "contact": True}}, "base_pos": [1, 0, 0.3], "yaw": 0.0,
              "command": {"vx": 0.3}}
    for n in (2, 50, 1000):
        draw_overlays(scn, status, [np.array([x, 0, 0.3]) for x in np.linspace(0, 2, n)])
        caps = [scn.geoms[i] for i in range(scn.ngeom) if scn.geoms[i].type == mujoco.mjtGeom.mjGEOM_CAPSULE]
        assert len(caps) == min(n - 1, MAX_PATH) and min(g.size[2] for g in caps) > 0, n   # 길이 0 선분 금지


def test_soil_regions_on_screen():
    """무른 흙 지역(foot_soil.regions)은 매니페스트 soil_regions와 상태 soil로 나가고, 두 렌더러가 그린다 (화면 전용)."""
    import mujoco
    from sim.stream import build_status
    from viz.mujoco_adapter import draw_overlays, status_text
    from viz.rviz_adapter import status_lines
    scn = yaml.safe_load((ROOT / "scenarios/soil_strip.yaml").read_text())
    sim = Simulation(scn)
    regions = sim.foot_soil.display_regions()
    manifest = check_manifest(_roundtrip(build_manifest(sim.model, sim.terrain, soil_regions=regions)))
    assert manifest["soil_regions"] == regions and regions[0]["name"] == "mud_strip" and regions[0]["region"] == [2.0, -10.0, 3.5, 10.0]
    assert regions[0]["rgba"][0] < 0.45                              # 진흙은 기본 지형색(0.55)보다 짙다
    st = build_status(sim, sim.data.qpos[:2].copy(), 0.0, 0)
    assert st["soil"] == "firm"
    sim.data.qpos[0] = 2.5
    assert build_status(sim, sim.data.qpos[:2].copy(), 0.0, 0)["soil"] == "mud_strip"
    assert any("soil:mud_strip" in ln for ln in status_lines(_roundtrip(build_status(sim, sim.data.qpos[:2].copy(), 0.0, 0)))[0])
    assert "soil mud_strip" in status_text(build_status(sim, sim.data.qpos[:2].copy(), 0.0, 0))[1]
    vs = mujoco.MjvScene(mujoco.MjModel.from_xml_string("<mujoco><worldbody/></mujoco>"), maxgeom=1000)
    status = {"feet": {}, "base_pos": [2.5, 0, 0.3], "yaw": 0.0, "command": {"vx": 0.3}}
    draw_overlays(vs, status, [], regions)
    caps = [vs.geoms[i] for i in range(vs.ngeom) if vs.geoms[i].type == mujoco.mjtGeom.mjGEOM_CAPSULE]
    assert len(caps) == 4 and min(g.size[2] for g in caps) > 0       # 테두리 네 변 (로봇 근처 ±3 m)
    assert build_manifest(sim.model, sim.terrain)["soil_regions"] == []   # 무른 흙이 없으면 빈 목록


def test_godot_bridge_messages():
    """Godot 중계기: 매니페스트·지형 패치·발자국으로 만든 지형 메시지가 스트림의 지형과 같고, 흙 지역은 그 색, 정보판 문구가 나온다.
    Godot 쪽(godot/main.gd)은 이 메시지로 메시만 만든다."""
    import base64
    import rclpy
    from sim.stream import TerrainPatchStream, build_status
    from std_msgs.msg import String
    from viz.godot_bridge import GodotBridge, status_lines
    scn = yaml.safe_load((ROOT / "scenarios/soil_strip.yaml").read_text())
    sim = Simulation(scn)
    sim.foot_soil.display[200, 240] = 0.05                       # 화면 발자국 깊이 하나 (격자점)
    from sim.stream import TerrainOverlayStream
    over = TerrainOverlayStream(sim.foot_soil.display_depth, sim.foot_soil.display.shape).update()
    rclpy.init()
    try:
        br = GodotBridge(0)                                       # 포트 0: 빈 포트
        br.on_manifest(String(data=json.dumps(build_manifest(sim.model, sim.terrain, soil_regions=sim.foot_soil.display_regions()))))
        br.on_patch(String(data=json.dumps(TerrainPatchStream(sim.terrain).full())))
        br.on_overlay(String(data=json.dumps(over)))
        t = br.terrain_msg()
        H = np.frombuffer(base64.b64decode(t["h"]), "<f4").reshape(t["nrow"], t["ncol"])
        rgb = np.frombuffer(base64.b64decode(t["rgb"]), "<f4").reshape(t["nrow"], t["ncol"], 3)
        xs = t["x0"] + np.arange(t["ncol"]) * t["dx"]
        ys = t["y0"] + np.arange(t["nrow"]) * t["dy"]
        r, c = int(np.argmin(np.abs(ys - sim.terrain.ys[200]))), int(np.argmin(np.abs(xs - sim.terrain.xs[240])))
        assert abs(H[r, c] - (sim.terrain.applied[200, 240] - 0.05)) < 1e-6        # 지형 - 발자국 깊이
        mud = rgb[:, (xs >= 2.0) & (xs <= 3.5)].mean(axis=(0, 1))
        firm = rgb[:, xs < 1.5].mean(axis=(0, 1))
        assert mud[0] < firm[0] - 0.15, (mud, firm)               # 진흙 띠는 짙다
        lines, alert = status_lines(_roundtrip(build_status(sim, sim.data.qpos[:2].copy(), 0.0, 0)))
        assert any(ln.startswith("soil firm") for ln in lines) and not alert
        assert status_lines({"info_lines": ["probe", "1"]}) == (["probe", "1"], False)   # 로봇이 아닌 출처 (replay_scm_probe)
        br.destroy_node()
    finally:
        rclpy.shutdown()


def test_godot_bridge_far_terrain():
    """Godot 중계기 먼 땅 (세계 지도가 가까운 창보다 클 때): 세계 지도 전체를 굵은 칸 (가까운 창 이동 단위를 나누는 묶음)으로,
    꼭짓점이 가까운 창 경계에 정확히 놓이고 그 높이가 가까운 땅과 같으며, 창 안의 칸은 구멍 (hole)으로 알려 그리지 않는다
    (높이를 내려 숨기지 않는다: 경계 꼭짓점 법선이 가까운 땅과 이어진다). 다른 꼭짓점은 둘레 k x k 칸 평균이라
    좁은 자국이 굵은 칸 사이에 놓여도 끊기지 않는다."""
    import base64
    import rclpy
    from sim.stream import TerrainPatchStream
    from std_msgs.msg import String
    from viz.godot_bridge import FAR_MAX_CELLS, GodotBridge, box_mean
    scn = yaml.safe_load((ROOT / "scenarios/two_cars_map.yaml").read_text())
    scn.pop("vehicles")
    sim = Simulation(scn)
    sim.terrain.applied[700, 330] -= 0.05                          # 가까운 창 경계 위 꼭짓점 하나 (자국 흉내)
    rut = np.abs(sim.terrain.xs - 8.6) < 0.06                    # 폭 15 cm 자국 (x 8.55 ~ 8.65 m: 가까운 창 밖)
    sim.terrain.applied[:, rut] -= 0.03
    rclpy.init()
    try:
        br = GodotBridge(0)
        br.on_manifest(String(data=json.dumps(build_manifest(sim.model, sim.terrain))))
        br.on_patch(String(data=json.dumps(TerrainPatchStream(sim.terrain).full())))
        assert br.has_far()
        dec = lambda m, k: np.frombuffer(base64.b64decode(m[k]), "<f4")          # noqa: E731
        near, far = br.terrain_msg(), br.terrain_far_msg()
        assert near["layer"] == "near" and far["layer"] == "far" and far["nrow"] * far["ncol"] <= FAR_MAX_CELLS
        k = int(round(far["dx"] / near["dx"]))
        assert 20 % k == 0, k                                       # 창 이동 단위 (1 m = 20칸)를 나눈다
        Hn = dec(near, "h").reshape(near["nrow"], near["ncol"])
        Hf = dec(far, "h").reshape(far["nrow"], far["ncol"])
        xf, yf = far["x0"] + np.arange(far["ncol"]) * far["dx"], far["y0"] + np.arange(far["nrow"]) * far["dy"]
        xn, yn = near["x0"] + np.arange(near["ncol"]) * near["dx"], near["y0"] + np.arange(near["nrow"]) * near["dy"]
        on_x = [int(np.argmin(np.abs(xf - x))) for x in (xn[0], xn[-1])]
        on_y = [int(np.argmin(np.abs(yf - y))) for y in (yn[0], yn[-1])]
        assert max(abs(xf[on_x[0]] - xn[0]), abs(xf[on_x[1]] - xn[-1]), abs(yf[on_y[0]] - yn[0]), abs(yf[on_y[1]] - yn[-1])) < 1e-6
        G = sim.terrain.applied
        rows = np.rint((yf + sim.terrain.half_y) / sim.terrain.res).astype(int)
        cols = np.rint((xf + sim.terrain.half_x) / sim.terrain.res).astype(int)
        truth = G[np.ix_(rows, cols)]
        assert far["hole"] == [on_y[0], on_y[1], on_x[0], on_x[1]], far["hole"]   # 가까운 창 경계 꼭짓점 사이 칸만 비운다
        border = np.zeros_like(Hf, bool)
        border[on_y, on_x[0]:on_x[1] + 1] = True
        border[on_y[0]:on_y[1] + 1, on_x] = True
        assert np.allclose(Hf[border], truth[border], atol=1e-6)    # 경계는 점 높이 (가까운 땅과 같다)
        mean = box_mean(G, rows, cols, k // 2)
        assert np.allclose(Hf[~border], mean[~border], atol=1e-6)    # 나머지는 둘레 평균
        cm = (xf > 8.3) & (xf < 8.9)                                 # 좁은 자국이 굵은 칸에서도 모든 줄에 보인다 (점 높이만 쓰면 사라진다)
        assert (Hf[:, cm].min(1) < -0.005).all()
        edge = Hf[on_y[0], on_x[0]:on_x[1] + 1]                     # 경계 꼭짓점 = 가까운 땅의 같은 자리
        assert np.allclose(edge, Hn[0, ::k], atol=1e-6)
        br.destroy_node()
    finally:
        rclpy.shutdown()


def test_drone_follows_and_streams():
    """촬영 드론 (sim/drone.py, 경로 계산형): 로봇 뒤 위쪽 목표로 수렴하고, 가속도 제한을 지키고, 가속 방향으로 기울며 (앞으로 가속하면
    앞이 숙여진다), 렌더 스트림 장면 목록과 위치에 나온다 (다른 엔진 바디와 같은 모양)."""
    from sim.drone import BODY, FollowDrone, RenderSources
    from viz.stream_decode import quat_to_matrix
    dr = FollowDrone({"offset": [-2.5, 0.0, 2.0], "max_speed": 3.0, "max_accel": 2.0, "start": [-2.5, 0.0, 2.3]})
    dt = 0.02
    robot = np.array([0.0, 0.0, 0.3])
    tilt_fwd = None
    prev_v = np.zeros(3)
    for k in range(1000):                                     # 20초: 로봇이 +x로 0.5 m/s (2초 뒤 출발)
        if k * dt > 2.0:
            robot = robot + [0.5 * dt, 0.0, 0.0]
        dr.update(dt, robot, 0.0)
        assert np.linalg.norm(dr.vel - prev_v) <= 2.0 * dt + 1e-9   # 가속도 제한
        prev_v = dr.vel.copy()
        if tilt_fwd is None and dr.acc[0] > 0.5:               # 앞으로 가속하는 순간: 몸체 x축 (앞)이 아래를 본다
            tilt_fwd = quat_to_matrix(dr.quat)[:, 0][2]
    assert tilt_fwd is not None and tilt_fwd < -0.03, tilt_fwd
    assert np.linalg.norm(dr.pos - dr.target(robot, 0.0)) < 0.4   # 0.5 m/s로 가는 로봇을 따라간다 (gain 1.5: 약 0.33 m 뒤처짐)
    R = quat_to_matrix(dr.quat)
    assert R[:, 0] @ [1.0, 0.0, 0.0] > 0.99                     # 머리는 로봇 쪽 (+x)
    m = dr.mop()
    assert m["drone_speed_max_mps"] <= 3.0 and m["drone_tilt_max_deg"] <= np.degrees(np.arctan(2.0 / 9.81)) + 1e-6
    src = RenderSources([None, dr])
    bodies = src.manifest_bodies()
    assert [b["name"] for b in bodies] == [BODY] and bodies[0]["entity"] == "drone" and len(bodies[0]["visuals"]) == 7
    assert all((ROOT / v["mesh"]).exists() for v in bodies[0]["visuals"])
    (name, pos, quat), = src.stream_poses()
    assert name == BODY and np.allclose(pos, dr.pos) and np.isclose(np.linalg.norm(quat), 1.0)


def test_shoe_shown_and_hidden():
    """설피 (foot_soil.shoe): 발마다 원판 바디가 렌더 스트림 장면 목록에 나오고, 신은 동안은 발 구 바닥에, 벗으면 땅속 깊이 (안 보임).
    설피가 없으면 장면 목록에 없다."""
    import contextlib
    import io

    import yaml
    from sim.runner import Simulation
    scn = yaml.safe_load((ROOT / "scenarios/soft_shoe.yaml").read_text())
    scn["duration"] = 9.0
    sim = Simulation(scn)
    try:
        src = sim.render_source
        bodies = src.manifest_bodies()
        names = ["shoe_" + n for n in sim.spec["robot"]["feet"]]
        assert [b["name"] for b in bodies] == names and all(b["entity"] == "shoe" for b in bodies), bodies
        from sim.rt_link import render_source as rt_render_source             # C++ 코어 경로 (sim.rt_link)도 같은 원판을 그린다
        assert [b["name"] for b in rt_render_source(sim).manifest_bodies()] == names
        assert all((ROOT / b["visuals"][0]["mesh"]).exists() for b in bodies)
        with contextlib.redirect_stdout(io.StringIO()):
            while sim.data.time < 3.0:                          # 신음
                sim.step_control()
        fs = sim.foot_soil
        poses = src.stream_poses()
        for (n, p, q), g in zip(poses, sim.foot_ids):
            foot = sim.data.geom_xpos[g]
            assert np.allclose(p[:2], foot[:2]) and np.isclose(p[2], foot[2] - fs.r + 0.5 * fs.shoe["thickness"]), (n, p, foot)
        with contextlib.redirect_stdout(io.StringIO()):
            while sim.data.time < 8.5:                          # 8초에 벗음
                sim.step_control()
        assert all(p[2] < -50 for _, p, _ in src.stream_poses())
    finally:
        sim.close()
    bare = yaml.safe_load((ROOT / "scenarios/soft_shoe.yaml").read_text())
    bare["foot_soil"].pop("shoe")
    bare["events"] = [e for e in bare["events"] if e["action"] != "set_shoe"]
    sim = Simulation(bare)
    try:
        assert sim.render_source is None
    finally:
        sim.close()


def test_godot_bridge_points():
    """Godot 중계기 점군: 센서 좌표계 PointCloud2 + world -> 센서 TF를 월드 좌표로 바꾸고, 높이 색은 낮을수록 파랑."""
    import mujoco
    from viz.godot_bridge import cloud_to_world
    from viz.ros_msgs import scan_to_msgs
    rng = np.random.default_rng(0)
    R = np.empty(9)
    mujoco.mju_quat2Mat(R, np.array([0.9, 0.1, -0.2, 0.3]) / np.linalg.norm([0.9, 0.1, -0.2, 0.3]))
    R = R.reshape(3, 3)
    p = np.array([1.0, -2.0, 0.3])
    pts = rng.normal(0, 2, (50, 3))
    msg, tf = scan_to_msgs("front_lidar", {"t": 1.0, "points": pts, "ring": np.zeros(50), "label": np.zeros(50), "p": p, "R": R})
    tr, q = tf.transform.translation, tf.transform.rotation
    xyz, rgb = cloud_to_world(msg, {"front_lidar": [tr.x, tr.y, tr.z, q.x, q.y, q.z, q.w]})
    assert np.abs(xyz - (pts @ R.T + p)).max() < 1e-5
    assert rgb[np.argmin(xyz[:, 2])][2] == 1.0 and rgb[np.argmax(xyz[:, 2])][0] == 1.0
    assert cloud_to_world(msg, {}) is None                      # TF를 아직 모르면 보내지 않는다


def test_godot_bridge_footholds():
    """Godot 중계기 디딜 곳: perception_markers가 만든 MarkerArray(odom 좌표)를 world -> odom TF로 옮겨 구와 선분으로 넘긴다."""
    from builtin_interfaces.msg import Time
    from control.ros_viz import perception_markers
    from viz.godot_bridge import markers_to_world
    legs = [{"leg": i, "swing": i % 2 == 0, "chosen": [0.3 * i, 0.1, -0.02], "nominal": [0.3 * i - 0.05, 0.12, -0.02]}
            for i in range(4)]
    snap = {"cells": np.zeros((1, 3)), "h_ref": 0.0, "legs": legs}
    _, feet = perception_markers(snap, Time())
    off = [0.5, -0.2, 0.01]
    spheres, lines = markers_to_world(feet, {"odom": [*off, 0.0, 0.0, 0.0, 1.0]})
    assert len(spheres) == 8 and len(lines) == 4                   # 다리마다 고른 곳 + 원래 자리, 옮긴 선분
    chosen = [s for s in spheres if s[3] >= 0.035]
    for leg, sph in zip(legs, chosen):
        assert np.allclose(sph[:3], np.add(leg["chosen"], off), atol=1e-6)
        assert np.isclose(sph[3], 0.05 if leg["swing"] else 0.035)
    assert np.allclose(lines[0][:6], [*np.add(legs[0]["nominal"], off), *np.add(legs[0]["chosen"], off)], atol=1e-6)
    assert markers_to_world(feet, {}) == ([], [])                  # odom TF를 아직 모르면 보내지 않는다


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn(); print(f"{name}: OK")
