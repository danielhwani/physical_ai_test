"""중립 렌더 스트림 인코더 (시뮬레이터 쪽). 계약: docs/render_interface.md

시뮬레이터는 "무엇이 어디에 있는가"만 내보내고, 그리는 방법(URDF, 마커, 액터)은 렌더러 어댑터가 정한다.
여기서 만드는 것은 모두 JSON 직렬화 가능한 dict이며 전송 수단(ROS2, UDP 등)과 무관하다.
  - 장면 매니페스트: 바디, 외형 메쉬, 지형 규격 (처음 한 번)
  - 지형 패치: 물리엔진에 반영된 높이 격자 중 바뀐 직사각형 영역
  - 상태: 시험 진행 값 (명령, 속도, 거리, 접촉, 이벤트, 최종 MOP)
바디 포즈는 표준 TF(/tf)로 보낸다.
"""
import base64
from pathlib import Path

import mujoco
import numpy as np

from .adapters import mj_quat_to_ros, quat_to_yaw
from .model_builder import SOIL_PLATE, TERRAIN_BODY

STREAM_VERSION = "1.1"     # 1.1: 바디에 entity (어느 개체의 바디인가: 센서가 자기 몸을 구분)
ROOT = Path(__file__).resolve().parent.parent
MESH_DIR = ROOT / "build/scene_meshes"
FOOT_NAMES = ("FL", "FR", "RL", "RR")


def export_meshes(model, mesh_dir=MESH_DIR):
    """MuJoCo가 컴파일한 메쉬를 OBJ로 내보낸다 (정점은 geom 좌표계).
    원본 OBJ는 MuJoCo의 메쉬 재중심화 때문에 geom 좌표계와 다르므로 쓰지 않는다."""
    mesh_dir.mkdir(parents=True, exist_ok=True)
    paths = {}
    for mid in range(model.nmesh):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_MESH, mid)
        path = mesh_dir / f"{name}.obj"
        if not path.exists():
            va, vn = model.mesh_vertadr[mid], model.mesh_vertnum[mid]
            fa, fn = model.mesh_faceadr[mid], model.mesh_facenum[mid]
            lines = [f"v {x:.6f} {y:.6f} {z:.6f}" for x, y, z in model.mesh_vert[va:va + vn]]
            lines += [f"f {i + 1} {j + 1} {k + 1}" for i, j, k in model.mesh_face[fa:fa + fn]]
            path.write_text("\n".join(lines) + "\n")
        paths[mid] = path.relative_to(ROOT).as_posix()
    return paths


COSIM_ID_BASE = 1000     # 다른 물리엔진 바디의 id 시작값 (MuJoCo 바디 id와 겹치지 않게)


def build_manifest(model, terrain, cosim=None, physics_source="MuJoCo", entity="go2", soil_regions=None):
    """cosim: 다른 물리엔진 연결(ChronoLink 등). 그 바디들도 같은 장면에 넣되 physics_source로 구분한다."""
    name = lambda t, i: mujoco.mj_id2name(model, t, i)  # noqa: E731
    meshes = export_meshes(model)
    bodies, visuals = [], []
    for b in range(1, model.nbody):
        if name(mujoco.mjtObj.mjOBJ_BODY, b) == TERRAIN_BODY or name(mujoco.mjtObj.mjOBJ_BODY, b).startswith(SOIL_PLATE):
            continue                                                # 물리용 지형 창·흙 받침판 (렌더러는 지형 패치로 그린다)
        parent = model.body_parentid[b]
        bodies.append({"id": b, "name": name(mujoco.mjtObj.mjOBJ_BODY, b),
                       "parent": "world" if parent == 0 else name(mujoco.mjtObj.mjOBJ_BODY, parent),
                       "physics_source": physics_source, "entity": entity})
    for g in range(model.ngeom):
        if model.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH or model.geom_bodyid[g] == 0:
            continue
        rgba = model.mat_rgba[model.geom_matid[g]] if model.geom_matid[g] >= 0 else model.geom_rgba[g]
        visuals.append({"body": name(mujoco.mjtObj.mjOBJ_BODY, model.geom_bodyid[g]),
                        "mesh": meshes[model.geom_dataid[g]],
                        "pos": model.geom_pos[g].tolist(), "quat": mj_quat_to_ros(model.geom_quat[g]).tolist(),
                        "rgba": [float(c) for c in rgba]})
    for k, b in enumerate(cosim.manifest_bodies() if cosim is not None else []):
        bodies.append({"id": COSIM_ID_BASE + k, "name": b["name"], "parent": "world",
                       "physics_source": b["physics_source"], "entity": b.get("entity", "hmmwv")})
        visuals += [dict(v, body=b["name"]) for v in b["visuals"]]
    return {
        "stream_version": STREAM_VERSION,
        "frame": "world",
        "conventions": {"coordinates": "REP-103 (x forward, y left, z up, right-handed)", "units": "m",
                        "quaternion": "x,y,z,w"},
        "asset_root": str(ROOT),
        "bodies": bodies,
        "visuals": visuals,
        "soil_regions": soil_regions or [],      # 무른 흙 지역 (화면 표시용: 이름, [x0, y0, x1, y1], 흙, rgba)
        "terrain": {"half_size": [terrain.half_x, terrain.half_y], "nrow": terrain.nrow, "ncol": terrain.ncol,
                    "z_range": [terrain.z_min, terrain.z_max],
                    "layout": "row-major; row i -> y = -half_y + i*dy, col j -> x = -half_x + j*dx"},
    }


def encode_heights(a):
    return base64.b64encode(np.ascontiguousarray(a, dtype="<f4").tobytes()).decode("ascii")


class TerrainPatchStream:
    """물리엔진에 반영된 지형(applied)의 변경분을 직사각형 패치로 만든다."""

    def __init__(self, terrain):
        self.terrain = terrain
        self.sent = None
        self.version = None

    def _patch(self, r0, r1, c0, c1):
        block = self.terrain.applied[r0:r1, c0:c1]
        return {"version": self.terrain.applied_version, "r0": r0, "c0": c0,
                "nrow": r1 - r0, "ncol": c1 - c0, "encoding": "base64-float32-le", "heights": encode_heights(block)}

    def full(self):
        self.sent = self.terrain.applied.copy()
        self.version = self.terrain.applied_version
        return self._patch(0, self.terrain.nrow, 0, self.terrain.ncol)

    def update(self):
        """반영 버전이 바뀌었으면 바뀐 셀을 감싸는 최소 직사각형 패치, 아니면 None."""
        if self.version == self.terrain.applied_version:
            return None
        self.version = self.terrain.applied_version
        diff = self.terrain.applied != self.sent
        if not diff.any():
            return None
        rows, cols = np.where(diff.any(1))[0], np.where(diff.any(0))[0]
        r0, r1, c0, c1 = rows[0], rows[-1] + 1, cols[0], cols[-1] + 1
        self.sent[r0:r1, c0:c1] = self.terrain.applied[r0:r1, c0:c1]
        return self._patch(int(r0), int(r1), int(c0), int(c1))


class TerrainOverlayStream:
    """화면 전용 지형 표시 깊이(예: 무른 흙 발자국)의 변경분 패치. 지형 패치와 같은 형식이고 heights는 원래 지형에서 내려갈 깊이(m).
    물리 지형(/sim/terrain_patch)과 따로 보내 센서(LiDAR)와 물리에는 들어가지 않는다."""

    def __init__(self, source, shape):
        self.source = source                  # 지금 표시 깊이 격자를 돌려주는 함수
        self.sent = np.zeros(shape, np.float32)
        self.version = 0

    def update(self):
        cur = self.source()
        diff = cur != self.sent
        if not diff.any():
            return None
        rows, cols = np.where(diff.any(1))[0], np.where(diff.any(0))[0]
        r0, r1, c0, c1 = int(rows[0]), int(rows[-1]) + 1, int(cols[0]), int(cols[-1]) + 1
        self.sent[r0:r1, c0:c1] = cur[r0:r1, c0:c1]
        self.version += 1
        return {"version": self.version, "kind": "display_depth", "r0": r0, "c0": c0, "nrow": r1 - r0, "ncol": c1 - c0,
                "encoding": "base64-float32-le", "heights": encode_heights(self.sent[r0:r1, c0:c1])}


def soil_monitor_status(sim):
    """로봇 쪽 무른 흙 알아채기 (control/soil_monitor.py)의 상태 + 설피를 신었나 (없으면 None).
    별도 프로세스 두뇌면 받은 보고로 다시 만든 sim.soil_remote (SoilMirror), 같은 프로세스면 보행기의 SoilMonitor."""
    mon = getattr(sim, "soil_remote", None)
    if mon is None:
        mon = getattr(getattr(sim, "controller", None), "soil_monitor", None)
        if mon is None or getattr(sim, "remote", None) is not None:
            return None
    fs = getattr(sim, "foot_soil", None)
    return dict(mon.status(), shoe=(fs.worn if fs is not None and fs.shoe else None))


def cliff_guard_status(sim):
    """로봇 쪽 절벽 감시 (control/cliff_guard.py) 상태 (없으면 None). 별도 프로세스 두뇌면 받은 보고로 다시 만든 sim.cliff_remote."""
    g = getattr(sim, "cliff_remote", None)
    if g is None:
        g = getattr(getattr(sim, "controller", None), "cliff_guard", None)
        if g is None or getattr(sim, "remote", None) is not None:
            return None
    return g.status()


def build_status(sim, start_xy, energy, late, final_mop=None):
    """시험 상태 값. 표시 형식(문구, 색)은 렌더러 어댑터가 정한다."""
    d = sim.data
    R = d.xmat[sim.base_id].reshape(3, 3)
    v_now = float((R.T @ d.qvel[:3])[0])
    # 보행 주기 안에서 순간 속도가 출렁이므로 약 0.5 s 지수 평균 (상태 갱신 주기 0.1 s 기준)
    sim.display_speed = v_now if getattr(sim, "display_speed", None) is None else \
        sim.display_speed + 0.2 * (v_now - sim.display_speed)
    dist = float(np.linalg.norm(d.qpos[:2] - start_xy))
    cot = energy / (sim.total_mass * 9.81 * dist) if dist > 0.05 else None
    ctrl, _, _ = sim.controller_desc.partition(":")
    return {
        "t": float(d.time),
        "controller": ctrl, "variant": sim.variant,
        "command": {"vx": float(sim.command_display[0]), "yaw_rate": float(sim.command_display[1])},
        "speed_avg": sim.display_speed, "distance": dist, "cot": cot,
        "base_pos": d.qpos[:3].tolist(), "yaw": float(quat_to_yaw(d.qpos[3:7])),
        "feet": {n: {"pos": d.geom_xpos[g].tolist(), "contact": bool(c)}
                 for n, g, c in zip(FOOT_NAMES, sim.foot_ids, sim.foot_contacts())},
        "late_steps": late,
        "vehicles": [] if sim.cosim is None or not sim.cosim.has_vehicle or not sim.cosim.vehicle_visible else [{
            "name": "hmmwv", "pos": sim.cosim.vehicle["pos"], "speed": sim.cosim.vehicle["speed"],
            "distance": float(np.linalg.norm(np.array(sim.cosim.vehicle["pos"][:2]) - d.qpos[:2]))}],
        "event": {"t": sim.last_event[0], "desc": sim.last_event[1]} if sim.last_event else None,
        "faults": {n: (None if f["until"] is None else round(f["until"] - d.time, 2)) for n, f in getattr(sim, "faults", {}).items()},
        "frozen": bool(getattr(sim, "frozen", False)),
        "soil": (sim.foot_soil.region_name_at(float(d.qpos[0]), float(d.qpos[1]))
                 if getattr(sim, "foot_soil", None) is not None else None),   # 몸통 아래 흙 (무른 흙을 켰을 때)
        "soil_monitor": soil_monitor_status(sim),                            # 로봇이 알아챈 무른 흙 (추정 침하, 경고, 설피)
        "cliff_guard": cliff_guard_status(sim),                              # 로봇이 본 절벽 (거리, 종류, 경고, 멈춤)
        "final_mop": final_mop,
    }


class StreamTap:
    """같은 프로세스 안에서 중립 스트림 메시지를 만든다 (ROS 없이). 센서 렌더러 등 소비자는 이 메시지만 받는다.
    내용은 ROS2 토픽과 같다: 매니페스트, 지형 패치(변경분), 바디 포즈(TF와 같은 x,y,z,w), 시각."""

    def __init__(self, sim):
        self.sim = sim
        self.source = getattr(sim, "render_source", sim.cosim)     # MuJoCo 밖 바디 (같은 프로세스 Chrono 또는 별도 프로세스 차)
        self.manifest = build_manifest(sim.model, sim.terrain, self.source,
                                       soil_regions=sim.foot_soil.display_regions() if getattr(sim, "foot_soil", None) else None)
        self.bodies = [(b["id"], b["name"]) for b in self.manifest["bodies"] if b["physics_source"] == "MuJoCo"]
        self.terrain = TerrainPatchStream(sim.terrain)
        self.started = False

    def patches(self):
        """처음엔 전체 지형, 이후엔 바뀐 영역. 반환: 패치 목록."""
        if not self.started:
            self.started = True
            return [self.terrain.full()]
        p = self.terrain.update()
        return [p] if p else []

    def poses(self):
        d = self.sim.data
        out = {n: (d.xpos[i].tolist(), mj_quat_to_ros(d.xquat[i]).tolist()) for i, n in self.bodies}
        if self.source is not None:
            out.update({n: (p.tolist(), q.tolist()) for n, p, q in self.source.stream_poses()})
        return out
