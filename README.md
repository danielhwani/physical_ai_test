# 4족 보행로봇 가상 필드시험 환경 (최소 구성)

`PhysicalAI_가상필드시험_논의정리.docx`의 구조를 **CPU 전용, 저사양 PC**에 맞춰 축소해 구현한 출발점.
i5-9400 / 8 GB RAM / GPU 드라이버 없음(llvmpipe) 기준으로, 시뮬레이션 시간 모드에서 실시간보다 약 9배 빠르게 동작한다.

## 설치

```bash
conda activate mj_ros                      # Python 3.10, ROS2 Humble rclpy는 시스템 패키지 사용
pip install -r requirements.txt
./scripts/fetch_models.sh                  # Unitree Go2 모델 (MuJoCo Menagerie, 고정 커밋)
```

### 자동 업데이트와 그래픽 드라이버 (2026-12-06)

**겪은 일**: 시험을 돌리던 중 Ubuntu 자동 업데이트 (`unattended-upgrade`)가 NVIDIA 드라이버를 580.178에서 580.196으로 올렸다
(12:01, 라이브러리와 커널 모듈 패키지). 실행 중인 커널에는 옛 모듈이 그대로 올라가 있어 새 라이브러리와 버전이 맞지 않고,
재부팅 전까지 OpenGL이 깨져 Godot가 뜨지 않았다:

```
Your video card drivers seem not to support the required OpenGL ES 3.0 version.   <- Godot
Failed to initialize NVML: Driver/library version mismatch                         <- nvidia-smi
NVRM version: ... Kernel Module 580.178.04 / NVML library version: 580.196          <- 올라간 모듈과 새 라이브러리
```

자동 업데이트는 CPU도 써서 (apt-check 45 %), 그 시간에 돌린 실시간 시나리오는 늦은 제어 주기가 평소보다 많았다.
**해결**: 재부팅. 확인은 `nvidia-smi`에 버전 표가 나오고 "mismatch"가 없으면 된다.

**다시 안 생기게: NVIDIA 드라이버와 커널을 자동 업데이트에서 뺀다** (일반 터미널, sudo 필요)

```bash
sudo tee /etc/apt/apt.conf.d/51unattended-no-nvidia > /dev/null <<'EOF'
// NVIDIA 드라이버와 커널은 자동 업데이트에서 뺀다 (작업 중 바뀌면 재부팅 전까지 OpenGL이 깨진다)
// 업데이트는 직접: sudo apt update && sudo apt upgrade, 그다음 재부팅
Unattended-Upgrade::Package-Blacklist {
    ".*nvidia";
    "linux-";
};
EOF
sudo unattended-upgrade --dry-run --debug 2>&1 | grep -iE "blacklist|nvidia" | head    # 확인 (설치는 하지 않음)
sudo rm /etc/apt/apt.conf.d/51unattended-no-nvidia                                        # 되돌리기
```

- 원래 설정 파일 (`50unattended-upgrades`)은 그대로 두고 파일을 하나 더 만든다. 목록은 두 파일 것이 합쳐진다.
- `".*nvidia"`: 이름에 nvidia가 들어간 패키지 모두 (`libnvidia-gl-580`, `nvidia-compute-utils-580`, `linux-modules-nvidia-580-...` 등).
- `"linux-"`: 커널도 함께 뺀다. 새 커널만 자동으로 깔리고 그 커널용 NVIDIA 모듈이 빠지면 다음 부팅에서 드라이버가 안 올라올 수 있어,
  커널과 드라이버를 늘 같이 직접 올린다.
- 직접 `sudo apt upgrade`를 하면 그때는 함께 올라간다 (자동만 막음). 작업이 없을 때 올리고, 드라이버나 커널이 올라갔으면 바로 재부팅한다.
- 다른 방법 `sudo apt-mark hold <패키지>`는 직접 업그레이드까지 막는다. 잊으면 보안 업데이트도 계속 막혀 이 PC에는 위 방법을 쓴다.

## 실행

```bash
conda activate mj_ros                      # 또는 ~/miniconda3/envs/mj_ros/bin/python
python -m sim.runner scenarios/flat_trot.yaml            # lockstep, 최대 속도, 화면 없음
python -m sim.runner scenarios/rough_rut.yaml --view     # MuJoCo 뷰어 (소프트웨어 렌더링이라 느릴 수 있음)
python -m sim.runner scenarios/flat_trot.yaml --realtime --rt   # 실시간 + SCHED_FIFO
python -m sim.runner scenarios/rough_rut.yaml --rviz     # RViz로 가시화 (MuJoCo는 물리엔진으로만 사용)
python -m sim.runner scenarios/hmmwv_follow.yaml --mjviz # MuJoCo 렌더러 어댑터로 가시화 (HMMWV 등 다른 엔진 바디도 실제 메쉬로)
#   RViz를 자동으로 띄우고 준비되면 시작한다. 끝난 뒤 RViz 창을 닫으면 종료, Ctrl+C로 중단해도 기록은 저장된다.
#   로봇 위 정보판(시각, 명령, 속도, 거리, CoT, 발 접촉, 이벤트, 지연 -> 종료 시 최종 MOP),
#   발 접촉(초록=접지), 명령 화살표(파랑), 경로(노랑). 같은 정보가 /sim/status(JSON)로도 나온다.
#   수동으로 띄우려면: --realtime --ros2 로 실행하고, python -m viz.rviz_adapter 를 따로 실행한 뒤,
#   conda를 끈 터미널에서 rviz2 -d config/go2.rviz --ros-args -p use_sim_time:=true
python -m sim.runner scenarios/rough_rut.yaml --policy policies/go2_trot_bc_est/card.yaml --view   # ONNX 정책
python train/imitate_trot.py                             # 모방학습 정책 재생성 (CPU 작업자 3개, 약 5분)
MUJOCO_GL=egl python -m sim.snapshot scenarios/rough_rut.yaml --t 5   # 오프스크린 스냅샷
python -m sim.runner scenarios/rough_rut.yaml --variant mjx   # MJX용 물리 설정 모델을 CPU에서 실행
python conformance/test_conformance.py                   # 결정성, IK-모델 일치
python conformance/test_specs.py                         # 관측 기준 벡터, 카드 관절 재배열, MJX 오버라이드 검증
python conformance/test_policy.py [card.yaml]            # 정책 카드/ONNX 입출력/결정성/추론 지연 (기본 go2_trot_bc)
python conformance/test_control.py                       # 로봇 경계: 알고리즘이 참값을 모름, 기구학, 다리 주행거리계, 재현
python conformance/test_lidar.py                         # LiDAR: 스트림만으로 재현, 지형 표면, 자기 몸 제외
python conformance/test_perception.py                    # 지형 인지: 높이 지도, 디딜 곳, LiDAR 지도 정확도, 점군만으로 재현, height_scan 규약
python conformance/test_ros_equivalence.py               # ROS 노드 = 같은 프로세스(20 ms 지연 흉내) (ROS2 필요)
python conformance/test_rt_core.py                       # C++ 실시간 코어: 규약 일치, 물리 비트 동일, 닫힌 고리 동일, 실시간 실행
python conformance/test_dis_console.py                   # DIS 콘솔: 핸드셰이크, 고장 주입, 실행 제어, 링크 감시, 제어권·인증·원본 기록, HMMWV 투입·흙(Chrono), 기록으로 비트 단위 재실행
python conformance/test_link_jitter.py                   # lockstep 통계적 명령 지연 (시드 결정성, 분포, 로봇 쪽 규칙)
python conformance/compare_link_timing.py <시나리오> --seeds 30   # 실시간 지연 vs lockstep 통계적 지연 비교 (실측 분포도 잰다)
python conformance/test_foot_soil.py                     # 무른 흙 발 상호작용 (SCM 기준 침하, 흙별 걷기)
python conformance/test_render_stream.py                 # 렌더 스트림 계약 (스트림만으로 장면 재구성 = 시뮬레이터)
python conformance/test_map_server.py                    # 맵 서버 1단계: 합치는 규칙 (min, NaN, 순서), 소유 영역, 서버 없이 / 있게 비트 동일
python conformance/test_map_remote.py                    # 맵 서버 2단계: 별도 프로세스 서버 + 클라이언트 (주고받기, 다른 바탕 거부, 감사, 늦게 붙기, 지연, 바탕 파일, 빈칸 복구, 이어 시작)
python conformance/test_map_base.py                      # 맵 서버 2c: 바탕 파일 (쓰고 읽기, 고친 타일 찾기, 시나리오 바탕 = 시작 지형)
python conformance/test_map_edit.py                      # 맵 서버 3a: 실행 중 운용자 편집이 물리에 들어가고, 재현 시나리오가 비트 동일 (약 40초)
python conformance/test_map_render.py                    # 맵 서버 3b: 변경 700개 뒤에 붙은 렌더러 (패치 토픽은 틀리고, 맵 서버는 같음)
python conformance/test_map_chrono.py                    # 맵 서버 3c: TCP 입구, ROS2 없는 클라이언트, Chrono 소유자 비트 동일 (약 1분)
python conformance/compare_variants.py [--policy card.yaml]   # cpu vs mjx 설정의 MOP 분포 비교
python conformance/probe_scm_injection.py [--record build/scm_press.npz] [--plot PNG]   # SCM에 바깥 높이 넣기: 접촉은 따라가고 다짐 이력은 안 넘어감 (docs/map_server.md 5.5). 어느 환경이든: chrono 환경으로 다시 실행
python conformance/probe_scm_compaction.py [--record build/scm_compaction.npz]   # 다짐 -> 단단한 흙 콜백: kphi ×25로 다짐 흉내 (약 1분)
python conformance/probe_scm_virtual_compaction.py [--record build/scm_virtual_compaction.npz] [--offset sinkage|iterate]   # 가상 다짐: 자국 전 높이를 넣고 한 번 다시 누르면 단일 SCM과 같음 (세 방법 비교, 약 35초)
python conformance/probe_scm_rolling.py [--record build/scm_rolling.npz]   # 구르는 구: 높이만 / 굴려서 가상 다짐 vs 단일 SCM (침하, 구름 저항, 약 30초)
python conformance/probe_scm_offset_compare.py [--record build/scm_offset_compare.npz]   # 가상 다짐 두 보정 비교: 되풀이 vs sinkage (약 1분 20초)
python conformance/probe_scm_wheel.py [--record build/scm_wheel.npz]   # 구동 바퀴: 미끄럼률, 여러 번 지나간 자리 (네 경우, 약 2분 30초. 기록 없이는 한 경우)
python conformance/plot_scm_probe.py build/scm_<시험>.npz [-o PNG]   # 기록에서 분석 그래프 (시뮬레이션 없이, 기본 docs/img/scm_*.png)
python conformance/replay_scm_probe.py [--probe press|rolling|wheel] [--speed 0.5] [--loop]   # 같은 기록을 Godot로 재생 (기록 없으면 시험부터. mj_ros 환경)
python conformance/make_obs_reference.py                 # (관측 명세를 바꾼 경우) 기준 벡터 재생성
python conformance/make_policy_reference.py <card.yaml>  # (ONNX를 바꾼 경우) 정책 입출력 기준 재생성
```

**전체 시험** (`conformance/test_*.py` 14개). pytest 없이 파일마다 `python`으로 돌리며, 한 파일 안에서는 첫 실패에서 멈춘다.
이 PC(메모리 7.7 GB)에서는 동시에 돌리지 말고 차례로 돌린다.
```bash
for f in specs conformance control link_jitter foot_soil policy render_stream terrain_window lidar perception ros_equivalence cosim dis_console rt_core; do
  python conformance/test_$f.py || echo "실패: test_$f"
done
```
마지막 전체 실행 (2026-10-17, DIS 콘솔 `soil`로 로봇 발 흙 바꾸기 추가 후, 로봇 경계 메시지 auto = `go2_rt_msgs` typed): **91개 모두 통과, 약 9분.**

| 시험 파일 | 개수 | 시간 | 다루는 것 |
|---|---|---|---|
| test_specs | 6 | 8 s | 관측 기준 벡터, 카드 관절 재배열, MJX 오버라이드 |
| test_conformance | 2 | 3 s | 결정성, IK-모델 일치 |
| test_control | 6 | 5 s | 로봇 경계, 기구학, 다리 주행거리계, 재현 |
| test_link_jitter | 5 | 5 s | 통계적 명령 지연: 시드 결정성, 분포, 로봇 쪽 규칙, C++ 경로 거부 |
| test_foot_soil | 9 | 30 s | 무른 흙: 지지력 식 = SCM 기준, 서 있는 침하, 구멍, 흙별 걷기, 쟁기질(수평·위), 화면 전용 발자국, 지역마다 다른 흙(진흙 띠), 옵션 끄면 모델 그대로 |
| test_policy | 4 | 3 s | 정책 카드, ONNX 입출력, 결정성, 추론 지연 |
| test_render_stream | 10 | 8 s | 스트림만으로 장면 재구성, 흙 지역 화면 표시, Godot 중계기 메시지·점군·디딜 곳 |
| test_terrain_window | 4 | 13 s | 움직이는 지형 창, 바뀐 셀만 보는 지형 반영 = 전체 비교 규칙 |
| test_lidar | 5 | 56 s | LiDAR 재현, 지형 표면, 자기 몸 제외 |
| test_perception | 6 | 20 s | 높이 지도, 디딜 곳, height_scan 규약 |
| test_ros_equivalence | 4 | 61 s | ROS 노드 = 같은 프로세스 (트롯, 정책 2종, 지형 인지) |
| test_cosim | 7 | 50 s | Chrono 연동, 바퀴 자국, 로봇 발자국 |
| test_dis_console | 13 | 111 s | DIS 콘솔, 고장, 제어권·인증, HMMWV·흙, 무른 흙 시나리오의 흙 바꾸기, 비트 단위 재실행 |
| test_rt_core | 13 | 196 s | C++ 코어: 비트 동일, 두뇌 연결 방식, 실시간, 콘솔 요청 재실행(예약·즉시), LiDAR, Chrono, 무른 흙 |

- 2026-10-11 오전 재실행에서 `test_dis_console_on_rt_core`가 한 번 실패했다 (실시간 0.976 m, Python 재현 0.978 m, 늦은 명령 0).
  원인을 찾아 고쳤다 (실시간 코어 절의 "콘솔 요청을 기록대로 다시 실행하기"). 그 전 표의 74개는 72개를 잘못 센 것이다.

시나리오 값은 파일을 고치지 않고 `--set 키=값`으로 바꿀 수 있다 (여러 번 가능, 없는 키는 오류, 바꾼 값은 기록 메타데이터에 남음).
`python -m sim.sweep <시나리오> --param <키> --values ...`는 값 하나를 바꿔 가며 MOP 비교표(`runs/sweep_*.csv`)를 만든다.
Chrono 시나리오의 MOP에는 지면 변형량(`deformed_cells`, `deform_mean_m`, `deform_max_m`)이 들어간다.

결과는 `runs/<시나리오>_<시각>/`에 `timeseries.parquet`(시계열, 메타데이터에 버전 조합)과 `summary.json`(MOP), `map_updates.json`(맵 서버 변경 기록 요약, `docs/map_server.md`)으로 남는다.

## 구성과 문서 대응

| 경로 | 역할 | 문서 |
|---|---|---|
| `specs/go2_control.yaml` | 관절 순서, 기본 자세, 행동 처리 경로(scale/clip/PD/토크 한계), 관측 정의·스케일·허용 오차 | §12.2 |
| `specs/go2_mjx_override.yaml` | MJX용 모델 차이 목록. 받아들인 항목(adopt)과 거부한 항목(reject)을 이유와 함께 기록 | §12.2 |
| `control/observation.py` | 관측 기준 구현 (numpy, qpos/qvel 배치만 사용). JAX·C++ 구현이 맞춰야 할 기준 | §12.2 |
| `scenarios/*.yaml` | 지형 패치, 시간 이벤트(명령 변경, 지형 변형). DIS 콘솔 이벤트도 같은 경로로 들어간다 | §10 |
| `dis_console/`, `sim/dis_server.py` | DIS 시나리오 콘솔: 봉투(`envelope.py`, DIS_test에서 가져옴), 규약(`protocol.py`), 콘솔(`console.py`), 시뮬레이터 쪽 서버 | §10 |
| `sim/terrain_service.py` | Terrain Map Service: 절대 높이 원천, heightfield 사전 할당, 발 근처 갱신 보류, 5 Hz 반영 | §5.1, §5.3 |
| `sim/model_builder.py` | Menagerie Go2 MJCF + heightfield 결합 (MjSpec) | §4 |
| `control/` | **보행 알고리즘 (시뮬레이터를 모름)**. `node.py` 로봇 상태 -> 관절 명령, `estimator.py` 상태 추정(IMU + 다리 주행거리계), `kinematics.py` 다리 기구학, `trot.py` 규칙 기반 트롯, `terrain_map.py` LiDAR 높이 지도, `foothold.py` 디딜 곳 평가, `onnx_policy.py` ONNX 정책, `interface.py` 명세 + 정책 카드, `clock.py` 명령 가속 제한·보행 위상, `ros_node.py` ROS2 노드 | §14 |
| `sim/robot_io.py` | 로봇 쪽 경계: 물리 참값 -> 센서 모델 -> 로봇 상태 메시지, 관절 명령 -> 모터(PD, 토크 한계) | §14 |
| `policies/go2_trot_bc_est/`, `policies/go2_trot_bc/` | 트롯 모방 정책 (추정값+지연 학습 / 참값 학습): `policy.onnx`, `card.yaml`(규약+출처), `train_log.json`, `io_reference.npz` | – |
| `train/imitate_trot.py` | DAgger 모방학습 (numpy MLP, ONNX 그래프 직접 구성, PyTorch 불필요) | §12 |
| `sim/runner.py` | 시나리오 실행, lockstep/실시간 두 모드, 넘어짐 판정, MOP 계산. 로봇 물리와 다른 프로세스 지휘도 한다 (아래 "러너가 하는 일") | §9.2, §13 |
| `sim/adapters.py` | 좌표계 변환 단일 지점 (MuJoCo / ROS2 REP-103 / UE5) | §6.3, §8 |
| `sim/stream.py` | 중립 렌더 스트림 인코더: 장면 매니페스트, 지형 패치, 상태. 그리는 방법은 모름 | §8 |
| `sim/ros2_bridge.py` | 중립 스트림의 ROS2 전송: `/tf`, `/clock`, `/joint_states`, `/sim/base_twist`, `/sim/scene_manifest`, `/sim/terrain_patch`, `/sim/status` | §6.3 |
| `viz/` | 렌더러 쪽 (물리 시뮬레이션 `sim/` import 금지). `stream_decode.py` 공용 디코더, `rviz_adapter.py` 중립 스트림 -> RViz, `mujoco_adapter.py` 중립 스트림 -> 그리기 전용 MuJoCo 모델 -> 뷰어 | §6, §8 |
| `config/go2.rviz` | RViz 설정 (로봇, 지형, 정보, 카메라가 몸통 추적). 시뮬레이션 시각을 쓰므로 `use_sim_time:=true` 필요 | – |
| `docs/render_interface.md` | 렌더 인터페이스 계약 (메시지, 규약, 어댑터 추가 방법, 계약 시험) | §8 |
| `docs/map_server.md` | 맵 서버 설계 초안 (타일, 바탕 배포 + 변경 동기화, 여러 물리엔진·렌더러가 같은 지형. 아직 구현 안 함) | §5.1 |
| `sim/chrono_link.py` | Chrono 연동 (러너 쪽): 프로세스 실행, 격자 정합 검사, 파이프라인 동기, 지형/차량 반영, 근접 판정 | §5 |
| `sensors/` | 엔진 무관 센서 모델 (`lidar.py` LiDAR, `proprio.py` 관절·IMU·발 힘 잡음). 명세는 `specs/go2_sensors.yaml` | §8 |
| `viz/sensor_renderer.py`, `viz/sensor_node.py` | 센서 렌더러 (중립 스트림 -> 장면 -> 레이캐스트 -> 점군)와 ROS2 별도 프로세스 노드 | §8 |
| `cosim/` | 엔진 간 연결 규약 `wire.py`(표준 라이브러리), Chrono 서버 `chrono_server.py`(chrono 환경) | §5 |
| `sim/recorder.py` | Parquet 기록, Virtual 출처와 버전 조합 기록 | §4, §9.2, §13.3 |
| `rt/`, `sim/rt_link.py` | C++ 실시간 코어 (물리, 로봇 쪽 경계, 고정 주기 루프)와 Python 관리 프로세스, 공유 메모리 규약 | §11 |
| `conformance/` | 결정성, IK-모델 일치, 관측 기준 벡터(`reference/obs_reference.npz`), 오버라이드-상류 일치, 변형 간 MOP 비교 | §12.3, §13.2 |

### 러너 (`sim/runner.py`)가 하는 일 (2026-11-28 정리)

러너는 `python -m sim.runner 시나리오.yaml`로 도는 **시나리오 실행기**다. 오케스트레이터 역할도 하지만, 로봇 물리를 직접 계산한다는 점이 다르다.
"로봇 시뮬레이터 + 시나리오 진행자 + 프로세스 지휘자"를 한 프로그램에 담았다.

| 구분 | 하는 일 |
|---|---|
| 시나리오 실행 | YAML을 읽어 지형, 로봇, 센서, 보행기를 만들고, 정한 시각에 이벤트 (명령, 지형 패치, 고장 등)를 넣는다 |
| 로봇 물리 (직접) | 로봇 MuJoCo를 제어 주기마다 돌리고, LiDAR와 같은 프로세스 보행 알고리즘을 부른다. 드론 (`sim/drone.py`)도 여기서 갱신한다 |
| 오케스트레이션 | 맵 서버, 차 프로세스 (`vehicles`), 같은 프로세스 Chrono 서버, ROS2 스트림, Godot와 중계기, RViz를 띄우고 시작과 끝을 맞춘다. 차에 공용 시각 0 신호 (GO)를 보낸다 |
| 기록과 판정 | 시계열과 점군을 기록하고, 끝나면 MOP (전진 거리, 넘어짐, 늦음, 차 결과, 드론 따라가기 등)를 계산한다 |

- 완전한 오케스트레이터와 다른 점: 다른 프로세스 (차, 맵 서버)는 러너의 자식 프로세스라 러너가 끝나면 함께 끝난다. 시계 기준도 러너가 정한다 (로봇 시뮬레이터가 중심).
  엔진들을 대등하게 묶어 조율만 하는 조정자는 아니다. 예외로 시험 스크립트 `conformance/probe_two_chrono.py`는 차 프로세스 둘과 맵 서버를 띄워 조율만 한다 (오케스트레이터에 가깝다).
- 러너와 다른 참가자의 통로: 차 프로세스는 표준 입출력 파이프와 맵 서버 TCP ("시나리오에서 차 여러 대 돌리기"의 "차 프로세스의 통로"),
  드론은 같은 프로세스에서 참값을 직접 읽는다 ("촬영 드론"), 렌더러는 중립 렌더 스트림 (ROS2 토픽). ROS 토픽은 렌더러와 별도 노드 (보행 알고리즘, 센서)에만 쓴다.
- **나중에 나눌 것** (아래 "앞으로 할 일"): 엔진과 참가자 (차, 드론, 다른 로봇, 실제 장비)가 늘면 한 프로그램에 담긴 역할을 나눠야 한다.
  (1) 오케스트레이터: 프로세스 띄우기·끝내기, 공용 시계, 시나리오 이벤트 배분.
  (2) 로봇 시뮬레이터: 로봇 물리, 로봇 쪽 경계, 센서. 다른 참가자와 같은 자격의 한 프로세스.
  (3) 판정자: 기록을 모아 MOP 계산 (지금은 러너 끝에서 한다).
  나눌 때 지금의 경계 (중립 렌더 스트림, 맵 서버, 로봇 경계 메시지, 차 프로세스의 표준 입출력 약속)를 그대로 쓰면 된다.

### 전체 구조: 시나리오 파일, 콘솔, 러너, 엔진, 렌더러 (2026-11-29 정리)

"무엇이 있는가"는 시나리오 파일, "언제 무엇을 하는가"는 시나리오 콘솔이 맡고, 러너가 그 사이에서 시각을 맞춰 적용한다.

```
 ┌──────────────────────┐   DIS PDU (UDP)                ┌───────────────────────────────────────────────┐
 │ 시나리오 콘솔         │  Action Request-R ───────────▶ │ 러너 sim.runner (mj_ros)                        │
 │ dis_console.console  │  ◀── Action Response-R          │                                               │
 │  · 대화형 dis>        │      (Pending / Complete / 거부) │  DIS 서버 sim/dis_server.py                    │
 │  · --script 파일      │  ◀── Data PDU 주기 보고 0.2 s   │   검사 → 이벤트 예약 (sim.events, 적용 시각)     │
 │  · --send 명령        │  ──▶ 생존 신호 1 s              │        │                                      │
 └──────────────────────┘                                 │        ▼ 제어 주기 (50 Hz)마다 그 시각이 되면    │
                                                          │  이벤트 적용 _apply_events                     │
 시나리오 파일 (YAML)                                       │   set_command → 보행 알고리즘                   │
  · 지형, 로봇, 센서, 보행기                                 │   add_patch   → 지형 (Terrain Map Service)     │
  · 차 자리 (길, 속도, start_when: console)                 │   fault       → 로봇 쪽 경계 (센서, 링크, 모터)  │
  · 드론 설정 (start_when: console)                         │   create / remove_entity ─┬→ 드론 켜기/끄기      │
  · events (없어도 됨)                                      │                          ├→ 차 관리자 spawn/remove│
        │ 처음에 읽음                                        │                          └→ 같은 프로세스 Chrono  │
        └──────────────────────────────────────────────▶  │   set_soil, freeze, stop                      │
                                                          │  로봇 MuJoCo, 보행 알고리즘, LiDAR, 드론          │
                                                          │  기록, MOP, scenario_replay.yaml (콘솔 이벤트 포함)│
                                                          └──┬────────────┬───────────────┬──────────────┘
                                          표준 입출력 파이프   │            │ ROS2           │ ROS2 /tf, 매니페스트,
                                          (START, STOP,      │            │ /map/*         │ 지형 패치
                                           ROBOT / READY,POSE)│            │                ▼
                                                  ┌──────────▼───┐   ┌────▼────────┐   ┌──────────────────┐
                                                  │ 차 프로세스 ×N │TCP│ 맵 서버      │   │ Godot 중계기       │──TCP──▶ Godot 창
                                                  │ (chrono 환경)  │◀─▶│ (ROS2 + TCP)│   │ viz/godot_bridge │
                                                  └──────────────┘   └─────────────┘   └──────────────────┘
 (선택) teleop_twist_keyboard ── ROS2 /cmd_vel ──▶ 러너 (--cmd-vel) 또는 보행 알고리즘 노드 (--controller-node)
```

| 구성 요소 | 맡는 일 | 모르는 것 |
|---|---|---|
| 시나리오 파일 | 무엇이 있을 수 있는지: 지형, 로봇, 차 자리, 드론 | 언제 나오는지 (`start_when: console`) |
| 콘솔 | 언제 무엇을 할지: 명령, 차와 드론 등장·퇴장, 고장, 흙, 종료 | 물리, 시뮬레이터 내부 (메시지로만 말한다) |
| DIS 서버 (러너 안) | 요청 검사, 적용 시각 예약, 응답, 주기 보고 | 콘솔이 사람인지 스크립트인지 |
| 러너 | 예약된 이벤트를 제어 주기 경계에서 적용, 로봇 물리, 다른 프로세스 지휘, 기록 | |
| 차 프로세스 | 숨어 기다리다 `START`면 출발, `STOP`이면 정지. 자국과 궤적 | 콘솔 (러너가 신호를 옮겨 준다) |
| 렌더러 (Godot, RViz) | 받은 결과를 그린다 (아래 Godot 절 "Godot는 렌더러만") | 물리 |

**`spawn car_b @+2` 한 줄이 흐르는 순서**
1. 콘솔: 마지막 주기 보고 시각 (예: 14.26초)에 2초를 더해 `Event_CreateEntity {entity_type: HMMWV, name: car_b, t_apply: 16.26}`을 보낸다 (1초 안에 응답이 없으면 같은 요청 번호로 다시).
2. DIS 서버: 검사 (차가 있는지, 콘솔 차인지, 이미 나왔는지, 적용 시각이 지나지 않았는지). 통과하면 예약 목록에 넣고 `Pending` (예정 시각), 아니면 이유 코드로 거부.
3. 러너: 시뮬레이션 시각이 16.26초가 된 제어 주기에서 적용. 차 관리자가 car_b 프로세스 표준 입력에 `START`를 쓰고 렌더러·LiDAR에 보이게 한다.
4. 차 프로세스: 50 ms 안에 `START`를 읽고 출발, 그때부터 궤적과 자국을 보낸다.
5. DIS 서버: 콘솔에 `Complete` (실제 적용 시각). 스크립트면 콘솔은 이것을 받고 다음 줄로 간다.
6. 주기 보고: 0.2초마다 `car_b:active x= y=`.

- 좋은 점: 같은 시나리오로 사람이 그때그때 몰 수도, 스크립트 여러 개로 다른 시험을 만들 수도 있다. 콘솔 이벤트도 적용 시각과 함께 기록되어 `scenario_replay.yaml`로 다시 돌린다
  (로봇 쪽은 같고 차는 실시간이라 같지 않다). 콘솔은 DIS 봉투에 JSON을 실어 UDP로 말하므로 다른 도구 (웹 UI, 다른 언어)도 붙일 수 있다. 모든 조작이 제어 주기 경계에서 적용된다.
- 한계: 차 자리는 시나리오에 미리 적는다 (즉석 새 차는 나중, 고스트 자리 필요). 콘솔은 터미널이다 (GUI는 그 위에 얹을 예정). `@+S`는 주기 보고 기준이라 최대 0.2초 앞당겨질 수 있다.
  차에 가는 신호는 러너가 파이프로 옮기므로 차가 러너의 자식 프로세스여야 한다.

## MJX 준비 사항

- **모델 차이**: Menagerie `go2_mjx.xml`은 원본과 솔버 설정(pyramidal cone, iterations 1), 관절 마찰, 발 반경(22→17.5 mm), **발 외 충돌 형상(전부 구로 단순화)**이 다르다. 이 항목은 `adopt`로 받아들였다.
  상류의 **무릎 토크 24 N·m(실기 45.43)**, 뒷다리 관절 범위 축소, 위치 서보 액추에이터는 실기 성능을 바꾸므로 `reject`했다.
  `test_specs.py`가 오버라이드 결과를 상류 파일과 대조하므로, Menagerie를 갱신했을 때 차이가 생기면 시험이 실패한다.
- **관측**: 실제 MJX 학습 환경을 만들 때 JAX 관측 함수는 `obs_reference.npz`의 입력(qpos, qvel, command, last_action)으로
  계산한 값이 `obs`와 `tolerance`(1e-5) 안에서 같아야 한다. float32 계산도 이 허용 오차를 통과하는 것을 확인했다.
- **차이의 계층**: `compare_variants.py` 결과(rough_rut, 시드 8개), 설정 단순화로 생긴 MOP 차이는 시드 간 편차보다 작다
  (전진 거리 +0.09 m, 표준편차 0.25~0.50 m). 단, 규칙 기반 보행기 기준이며 학습 정책은 단순화된 충돌 형상을 이용할 수 있으니 정책이 생기면 다시 비교한다.

## 로봇 경계: 보행 알고리즘은 참값을 모른다 (문서 §14)

```bash
python -m sim.runner scenarios/flat_trot.yaml                                 # 알고리즘을 같은 프로세스에서 (결정적)
python -m sim.runner scenarios/flat_trot.yaml --controller-node --rviz         # 알고리즘을 별도 ROS2 노드로
python conformance/test_control.py
```

```
[로봇 쪽 sim/]                                              [알고리즘 쪽 control/ (sim, MuJoCo를 모름)]
 MuJoCo 참값 -> 센서 모델(sensors/proprio.py) -> 로봇 상태 ──▶ 상태 추정(IMU 자세 + 다리 주행거리계)
   관절 엔코더 q, dq / IMU 자세(AHRS), 각속도, 가속도 / 발 힘        -> 트롯 보행기 또는 ONNX 정책
 관절 명령(목표각 + PD 게인 + 앞먹임 토크) -> 모터(토크 한계) ◀── 관절 명령
                                                           ◀── 이동 명령 (운용자: 지금은 시나리오 이벤트)
```

- **로봇 상태** (Unitree LowState를 본뜸): `t, q[12], dq[12], imu{quat(x,y,z,w), gyro, accel}, foot_force[4]`. 몸통 위치·속도 참값은 없다.
  센서 잡음·편향·방향 표류는 `specs/go2_sensors.yaml`의 `proprio` (난수 시드 = 시나리오 seed).
- **상태 추정**: 자세는 IMU 출력, 몸통 속도는 다리 주행거리계 (디딘 발의 **접촉점**이 움직이지 않는다고 보고 관절 속도로 역산).
  Go2 발은 구라서 딛는 동안 굴러, 발 중심 고정 가정은 약 10% 과소추정했다 (평지 편향 -0.038 -> -0.003 m/s로 보정).
  요철·바퀴 자국에서는 발이 미끄러져 오차가 커진다 (편향 +0.03~0.05 m/s). 실제 로봇의 다리 주행거리계와 같은 한계다.
- **관절 명령** (Unitree LowCmd를 본뜸): `q_des, dq_des, kp, kd, tau_ff`. 정책 카드의 PD 게인은 알고리즘이 명령에 실어 보내고,
  토크 한계는 로봇 쪽이 지킨다.
- **별도 노드** (`--controller-node`): `/robot/low_state`(`go2_rt_msgs/LowState`) + `/robot/imu`, `/robot/joint_states`(측정값) -> `control/ros_node.py`
  -> `/robot/low_cmd`(`go2_rt_msgs/LowCmd`). 메시지 형식은 아래 "로봇 경계 ROS2 메시지". 운용자 명령은 `/cmd_vel`(원격 조종 도구, 즉시 적용)과 `/cmd_vel_stamped`(시나리오 이벤트, 시각을 붙여 그 시각 상태부터 적용). 로봇 쪽은 마지막으로 받은 명령을 실행하고, 명령 지연을 MOP
  (`cmd_latency_ms_*`)로 기록한다. 이 PC에서 지연은 항상 20 ms(1주기)였고, 같은 프로세스에서 1주기 지연을 넣은 결과와 같다.
  (처음에는 수신 메시지를 한 주기에 하나씩만 처리해 명령이 밀려 넘어졌다 -> 쌓인 메시지를 모두 비우도록 수정)
- **MOP**: 추정 오차 `est_speed_rmse_mps`(전진 속도, 순간값 대비), `est_yaw_err_end_deg`. 판정자 쪽(러너)만 참값과 비교한다.

**참값(완벽한 인지) -> 추정값 -> 추정값 + 연결 지연 비교** (전진 거리 m / 측방 m)

| 시나리오 | 참값, 지연 없음 | 추정값, 지연 없음 | **추정값 + 20 ms 지연 (= ROS 배치, 현재 기본)** | 속도 추정 RMS 오차 |
|---|---|---|---|---|
| flat_trot | 3.90 / +0.75 | 3.92 / +0.81 | 3.92 / +0.74 | 0.05 m/s |
| rough_rut | 4.48 / -0.64 | 4.25 / +0.19 | 4.03 / -0.12 | 0.10 m/s |
| vehicle_crossing | 2.18 (자국에 걸림) | 2.25 (자국에 걸림) | 2.10 (자국에 걸림. 이전 2.01 넘어짐) | 0.12 m/s |
| hmmwv_follow | 4.10 / +0.20 | 2.42 / +1.45 | 1.93, **12.3초에 넘어짐** (이전 2.82 / +0.40) | 0.18 m/s |
| footprints | 4.77 / +0.04 | 4.78 / +0.05 | 4.76 / +0.14 | 0.05 m/s |
| 정책 go2_trot_bc, flat_trot | 4.11 | 4.16 / -0.70 | **2.33 / -4.35** | 0.05 m/s |
| 정책 go2_trot_bc, rough_rut | 4.49 / -1.24 | 2.72 / -2.79 | **0.55 / -3.64** | 0.10 m/s |
| 정책 go2_trot_bc_est, flat_trot | – | – | **4.24 / -1.27** | 0.04 m/s |
| 정책 go2_trot_bc_est, rough_rut | – | – | **3.86 / +0.26** | 0.11 m/s |

트롯 줄의 마지막 열은 2026-10-08 보행기 수정(속도 보정 와인드업 방지, 다리 처짐 시 일어서기) 뒤 다시 잰 값이다 (시나리오 기본 시드 한 번).
앞의 두 열과 속도 추정 오차는 그 전 보행기로 잰 비교용 값이다. 정책 줄은 수정 뒤에도 같았다 (보행기를 쓰지 않음).

(속도 추정 오차는 추정값을 그 추정이 쓴 로봇 상태 시각의 참값과 비교한다. 별도 노드에서도 `/control/estimate`로 받아 같은 값이 나온다)

바퀴 자국 안을 걷는 `hmmwv_follow`처럼 발이 미끄러지는 곳에서 속도 추정이 틀어져 성능이 떨어진다.
트롯 보행기는 20 ms 지연에도 거의 그대로지만, 참값·지연 없이 모방학습한 정책 `go2_trot_bc`는 지연이 들어가자 크게 무너진다.

### 연결 지연: 학습·시험은 같은 프로세스로 빠르게, 결과는 ROS 배치와 같게

```bash
python -m sim.runner scenarios/flat_trot.yaml --policy policies/go2_trot_bc_est/card.yaml                       # 같은 프로세스 (지연 흉내, 결정적)
python -m sim.runner scenarios/flat_trot.yaml --policy policies/go2_trot_bc_est/card.yaml --controller-node --rviz   # ROS 노드 (실제 배치)
python conformance/test_ros_equivalence.py     # 두 실행이 같은 MOP를 내는지 (ROS2 필요, 약 1분)
```

- 별도 ROS 노드로 돌리면 명령은 항상 한 주기(20 ms) 늦게 실행된다 (상태 발행 -> 노드 계산 -> 다음 주기에 수신).
  같은 프로세스 실행도 `specs/go2_control.yaml`의 `link.latency_steps: 1`만큼 명령을 늦춰 실행한다.
  시나리오에서 `control_link: {latency_steps: N}`으로 바꿀 수 있다 (0 = 이전 동작).
- 이 지연을 넣으면 같은 프로세스 실행과 ROS 노드 실행의 MOP가 소수 셋째 자리까지 같다 (트롯, 두 정책 모두 확인).
  그래서 학습과 대량 시험은 빠르고 결정적인 같은 프로세스로 하고, 최종 판정 MOP는 `--controller-node`로 남긴다.
- 실기에서는 지연이 일정하지 않으므로, 학습 때는 지연을 0~2주기에서 무작위로 바꾼다 (`train/imitate_trot.py`).

### 통계적 명령 지연: lockstep에서 실시간과 비슷한 지연 패턴 (2026-10-11)

고정 지연만 쓰면 lockstep 시험의 명령은 언제나 정확히 한 주기 늦다. 실시간 실행과 실제 링크에서는 가끔 더 늦거나 사라진다.
시나리오 `control_link`에 분포를 주면 명령마다 추가 지연을 뽑아, 그 "가끔 늦는" 상황을 결정적으로(시드로) 재현한다 (`sim/link_jitter.py`).

```bash
python -m sim.runner scenarios/flat_trot_jitter.yaml                            # 이 PC 실측 분포 (ROS2 두뇌, 아래 표)
python -m sim.runner scenarios/rough_rut.yaml --set 'control_link.extra_steps_probs=[0.05,0.02]' --set control_link.drop_probability=0.01   # 거친 링크
python -m sim.sweep scenarios/rough_rut.yaml --param seed --values 0 1 2 3 4 --set 'control_link.extra_steps_probs=[0.004]'           # 시드 여러 개로 통계 비교
python conformance/test_link_jitter.py                                          # 시험 (약 5초)
```
```yaml
control_link:
  latency_steps: 1               # 기본 지연 (지금과 같음)
  extra_steps_probs: [0.004]     # 명령마다 +1주기, +2주기, ... 늦을 확률 (실측 히스토그램을 그대로)
  # late_probability: 0.02       # 또는 약식: 늦을 확률, 늦으면 1..max_extra_steps 주기 균등 (extra_steps_probs와 함께 쓰지 않음)
  # max_extra_steps: 2
  drop_probability: 0.0          # 명령이 사라질 확률 (무선 손실)
```
**켜고 끄기**: 분포를 주지 않으면 이전과 똑같이(비트 단위로) 돈다. 이때도 고정 한 주기 지연(20 ms, `link.latency_steps: 1`)은 있다.
빠지는 것은 랜덤 추가 지연과 손실뿐이다.

| 실행 | 지연 |
|---|---|
| `flat_trot.yaml`, `rough_rut.yaml` 등 기존 시나리오 (옵션 없음) | 고정 20 ms (이전과 비트 동일) |
| 기존 시나리오 + `--set control_link...` | 고정 20 ms + 랜덤 추가 지연·손실 |
| `flat_trot_jitter.yaml` (파일 안에 `extra_steps_probs: [0.004]`) | 고정 20 ms + 랜덤 (실측 0.4%). 끄려면 `--set 'control_link.extra_steps_probs=[]'` |

- **로봇 쪽 규칙**은 C++ 코어와 같다: 도착한 명령 중 가장 새 것(계산에 쓴 상태 시각이 가장 늦은 것)을 실행하고, 지금 실행 중인 것보다
  오래된 명령은 버린다(뒤늦게 와서 추월당한 명령). 새 명령이 없으면 마지막 명령을 유지한다. 링크 두절 전에 보낸 명령은 복구 뒤 버린다.
  그래서 +2주기로 뽑힌 명령도 다음 명령에 추월당하면 실행되지 않고, 실행한 명령의 나이는 대개 20 ms, 가끔 40 ms다.
- **결정성**: 난수는 시나리오 시드로 정해진다 (같은 시드 = 같은 지연 순서). 센서 잡음 난수와 따로 뽑으므로 지연을 켜도 잡음 순서는 같다.
  분포를 주지 않으면 이전 고정 지연 경로 그대로다 (flat_trot 시계열 비트 동일 확인).
- **`--set control_link...`**: `control_link`가 없는 시나리오에도 만들 수 있다 (`OPTIONAL_SECTIONS`). 목록 값은 따옴표로 감싼다.
- **MOP**: `cmd_late_steps`(실행한 명령이 기본 지연보다 오래된 주기 수, `sim.rt_link` 실시간 MOP와 같은 뜻, 모든 실행에 나옴),
  지연을 켰을 때 `link_cmds_sent / late / dropped / stale`, `link_extra_steps_hist`. 기록 메타데이터 `control_link.jitter`에 분포가 남는다.
- **적용 범위**: `sim.runner`의 같은 프로세스 실행 전용. `--controller-node`(별도 ROS2 노드)는 실제 지연을 쓰므로 무시하고 알린다.
  `sim.rt_link`(C++ 코어)는 이 설정이 있으면 실행하지 않는다 (실시간은 실제 지연, lockstep 비트 동일 비교가 깨지므로).

**이 PC 실측 분포** (C++ 실시간 코어 `sim.rt_link`, flat_trot, 시스템 튜닝 없음, 시작 0.5초 제외. 기록의 `cmd_state_t`로 셈):

| 두뇌 | 실행 | 제어 주기 | +1주기 | +2주기 이상 |
|---|---|---|---|---|
| inproc | 12초 | 600 | 0 | 0 |
| shm | 12초, 지형 인지 60초 | 약 3600 | 0 | 0 |
| ros (같은 PC) | 12초, 60초 ×2 | 6548 | 27 (0.41%) | 0 |
| ros, 지형 인지 | 60초 | 2976 | 0 | 0 |

`flat_trot_jitter.yaml`의 `[0.004]`는 ros 두뇌의 값이다. 다른 PC의 두뇌나 무선 링크는 그 장비에서 같은 방법으로 재서 넣는다.

**예 (rough_rut, 시드 0~4, 시드는 지형과 지연 순서를 함께 바꿈)**:

| 링크 | 넘어짐 | 전진 평균 (m) | 측방 표류 절댓값 평균 (m) | CoT 평균 |
|---|---|---|---|---|
| 고정 한 주기 | 0/5 | 3.96 | 0.16 | 3.87 |
| 실측 `[0.004]` | 0/5 | 3.94 | 0.35 | 3.80 |
| 거친 링크 `[0.05, 0.02]` | 0/5 | 3.65 | 0.39 | 4.35 |

- 0.4%만 늦어도 개별 실행 결과는 바뀐다 (걸음이 조금씩 달라지며 퍼짐). 그래서 한 번의 실행으로 비교하지 말고 시드 여러 개로 본다.
- 이 규칙 기반 트롯은 5~7% 늦는 링크에서도 넘어지지 않지만 전진이 줄고 표류와 CoT가 는다.

**검증: 실제 실시간 실행과 비교** (2026-10-11, rough_rut, 시드 0~29, 이 PC, 시스템 튜닝 없음)

```bash
python conformance/compare_link_timing.py scenarios/rough_rut.yaml --seeds 30    # 약 13분. --brain shm|inproc|ros, --keep
```
시드마다 A: lockstep 고정 한 주기, C: C++ 실시간 코어 + ROS2 두뇌(실제 지연), B: lockstep + C에서 잰 분포, B0: lockstep + `[0.004]`(flat_trot 실측).

| | A 고정 | C 실시간 (실제) | B 잰 분포 (`[0.0045]`, 시드 10~29는 `[0.0043]`) | B0 `[0.004]` |
|---|---|---|---|---|
| 넘어짐 | 0/30 | 0/30 | 0/30 | 0/30 |
| 전진 평균 ± 표준편차 (m) | 3.73 ± 0.73 | 3.69 ± 0.70 | 3.87 ± 0.51 | 3.85 ± 0.45 |
| 측방 표류 절댓값 평균 (m) | 0.39 | 0.43 | 0.42 | 0.39 |
| CoT 평균 ± 표준편차 | 4.32 ± 1.65 | 4.40 ± 1.61 | 3.97 ± 0.73 | 3.98 ± 0.61 |
| 같은 시드 A와 전진 차이 평균 (m) | 0 | 0.44 | 0.55 | 0.41 |
| 실행별 늦은 명령 수 (평균, 분산) | 0 | 3.17, 4.70 | 3.10, 2.64 | |

- **실제 분포**: 실시간 21780주기 중 95주기(0.44%)가 한 주기 더 늦었고, 두 주기 이상 늦거나 사라진 명령은 없었다. flat_trot에서 잰 0.4%와 같다.
  늦게 걸린 고장·지형 변경(`late_applies`)은 0.
- **실시간과 lockstep의 차이는 명령 시각뿐이다**: 늦은 명령이 하나도 없던 실시간 실행 2개(시드 9, 13)는 lockstep과 결과가 같았다.
- **한 실행에 주는 영향의 크기는 맞다**: 같은 시드에서 고정 지연 결과와의 차이가 실제(C) 0.44 m, 모델(B) 0.55 m, B0 0.41 m로 비슷하다.
  0.4%의 늦은 명령은 결과를 한쪽으로 미는 것이 아니라 걸음을 조금씩 바꿔 퍼뜨린다 (시드마다 늘기도 줄기도 함).
- **시드 30개의 MOP 분포로는 넷을 구분하지 못한다**: 평균 차이와 표준편차 차이의 부트스트랩 95% 구간이 모두 0을 포함한다
  (C-A 전진 [-0.39, 0.34] m, C-B 전진 [-0.50, 0.12] m, C-B CoT [-0.11, 1.12]). 이 PC의 이 정도 지연에서는 고정 지연 lockstep도
  실시간과 통계적으로 구분되지 않으므로, 통계적 지연이 MOP 분포를 실시간에 "더 가깝게" 만든다는 근거도 아직 없다.
  다만 B·B0의 표준편차가 A·C보다 작은 경향(전진 0.51 vs 0.70, CoT 0.73 vs 1.61)은 구간이 0에 가까워, 시드를 늘리면 차이가 드러날 수 있다.
- **실제 지연은 조금 몰려 온다**: 실행별 늦은 명령 수의 분산이 평균보다 크다 (실제 4.70 / 3.17, 모델 2.64 / 3.10). 시작 직후, 지형 패치
  이벤트(4초) 부근에 몰리는 실행이 있었다 (한 실행에서 4.04~4.72 s 사이 4번). 명령마다 독립으로 뽑는 지금 모델은 이 몰림을 만들지 않는다.
- **정리**: 통계적 지연의 쓸모는 (1) 실측보다 거친 링크(무선, 다른 PC, 부하)를 결정적으로 시험하는 것, (2) "가끔 늦는" 상황을 시드로 재현하는 것이다.
  이 PC의 같은 PC 링크(0.4%)에서는 고정 지연 lockstep만으로도 실시간과 같은 MOP 분포를 낸다. 다른 장비에서는 이 스크립트로 분포를 다시 잰다.
  몰림을 넣는 모델(예: 두 상태 마르코프)은 몰림이 MOP에 영향을 주는 경우가 확인되면 넣는다.

**구조와 `--rviz`: 실시간처럼 보여도 lockstep이다.**

```
           시나리오 yaml (+ control_link 지연 분포)
                │
                ▼
  제어기 ◄──[링크 지연 모델]──► runner ◄──► MuJoCo (물리 10스텝 = 제어 1주기 20 ms)
 (트롯 두뇌)                     │   └─ 벽시계 페이싱: 계산이 앞서면 sleep (--realtime, --rviz면 자동)
  같은 프로세스                  │
                    ┌────────────┼────────────┐
                    ▼            ▼            ▼
              RViz (ROS2 토픽)  MOP 계산    runs/ 기록
              (보여주기만)
```
- `--rviz`를 주면 `--realtime`이 자동으로 켜진다. runner는 한 제어 주기를 계산한 뒤, 시뮬레이션 시각이 벽시계보다 앞서 있으면
  그만큼 잠든다. 이 PC에서 한 주기 계산은 20 ms보다 훨씬 짧아 화면이 실제 시간 속도로 흐른다. 속도를 맞추는 것은 RViz가 아니라 runner다.
- 계산 순서는 그대로이고 기다리기만 넣으므로 결과는 `--rviz` 없이 돌린 것과 같다 (두뇌가 같은 프로세스, 지연은 시드로 결정).
  통계적 지연을 켜도 마찬가지다. 한 주기 계산이 20 ms를 넘으면(Chrono 시나리오 등) 화면만 느려지고 결과는 같다.

| | `sim.runner --rviz` | `sim.rt_link` 실시간 |
|---|---|---|
| 시간 기준 | 시뮬레이션 시각 (벽시계에 맞춰 늦출 뿐) | 벽시계 (몸은 기다리지 않음) |
| 두뇌가 늦으면 | 다 계산할 때까지 기다림 | 지난 명령으로 진행 (실제로 늦음) |
| 계산이 20 ms를 넘으면 | 화면이 느려짐 (`late_control_steps`), 결과는 같음 | 주기 초과, 결과가 달라짐 |
| 지연 | 고정 한 주기, 또는 시드로 뽑은 통계적 지연 | 실제 지연 |

즉 `sim.runner --rviz`는 lockstep을 사람이 볼 수 있는 속도로 재생하는 것이고, 통계적 지연은 그 lockstep 안에서 `sim.rt_link` 실시간의
지연 패턴을 흉내 낸다.

## 센서: LiDAR (문서 §8)

```bash
python -m sim.runner scenarios/rough_rut.yaml --sensor front_lidar --rviz        # 점군을 RViz로 (/sensors/front_lidar/points)
python -m sim.runner scenarios/vehicle_crossing.yaml --sensor front_lidar --rviz # HMMWV도 점군에 잡힘
python conformance/test_lidar.py
```

- **구조**: 센서 모델(`sensors/lidar.py`: 스캔 패턴, 장착 위치, 거리 잡음, 누락)은 엔진·ROS와 무관하고, 광선 거리만
  `raycast` 함수로 받는다. 레이캐스트는 `viz/sensor_renderer.py`가 **중립 스트림 메시지만으로** 재구성한 장면(지형 창 + 로봇 +
  다른 엔진 물체)에 MuJoCo를 기하 계산기로만 써서 한다. 시뮬레이터 상태를 직접 읽지 않으며, 같은 프로세스(StreamTap, 결정적)나
  별도 ROS 노드(`--sensor-node`)로 돈다. MuJoCo 물리 모델에 없는 Chrono HMMWV도 보인다.
- **명세**: `specs/go2_sensors.yaml`의 `front_lidar` (Go2 L1 참고: 10 Hz, 앞쪽 180도 x 24채널 = 2904 광선, 거리 잡음 1 cm).
  시나리오 `sensors: [front_lidar]` 또는 `--sensor front_lidar`로 켠다. 자기 몸은 레이캐스트에서 뺀다.
- **출력**: ROS2 `/sensors/front_lidar/points` (PointCloud2, 센서 좌표계, 필드 x y z ring label(0 지형, 1 다른 물체)),
  `/tf`에 world -> front_lidar. 기록 폴더에 `front_lidar.npz` (프레임별 점군과 센서 자세).
- **결정성**: 시뮬레이션 시간에 맞춰 같은 프로세스에서 스캔하고, 잡음은 (seed, 프레임 번호) 난수라 같은 실행은 같은 점군.
- **정확도 (시험)**: 잡음 없는 점이 heightfield 삼각형 면에서 1 mm 안 (요철 + 바퀴 자국). 수직 광선이 요철 heightfield를
  약 2% 빠져나가는 MuJoCo `mj_ray` 특성은 LiDAR의 비스듬한 광선에서는 나타나지 않았다 (17,280개 중 0개).
- **성능 (이 PC)**: 처음에는 스캔 1회 약 90 ~ 110 ms였다. 2026-11-17에 지형 광선을 직접 계산해 차 시나리오 지형에서 약 5 ms, `rough_rut`에서 약 28 ms가 됐다 (아래 "지형 광선을 직접 계산").
- **지형 광선을 직접 계산** (2026-11-17, `viz/sensor_renderer.py` `terrain_raycast`):
  - **왜**: 로봇 시뮬레이터가 실시간 1배를 못 따라갔다 (0.74배 안팎. 차 없이 로봇만 최대 속도로 돌려도 0.76배라, 차 프로세스와의 CPU 경쟁이 아니다).
    프로파일 (차 시나리오에서 차를 뺀 것, 42초): 제어 반복 54.7초 중 **LiDAR 광선 계산 (`mj_multiRay`) 42.8초 (78 %)**, 물리 (`mj_step`) 3.5초, 보행기 4.7초.
    10 Hz LiDAR 한 번 (광선 2904개)에 102 ms라, 주기 100 ms를 혼자 다 썼다.
  - **MuJoCo에서 비싼 광선**: 광선 하나의 비용이 높이각에 따라 크게 달랐다 (발밑 −60° ~ −20°: 5 µs, −20° ~ −5°: 48 µs, 거의 수평 −5° ~ 0°: **287 µs**,
    위로 0° ~ 10°: **101 µs**. 위쪽 광선은 땅에 맞지도 않는다). 거리 제한 (cutoff)을 30 m에서 3 m로 줄여도 시간이 같았다.
    MuJoCo가 heightfield에 선언한 높이 범위 전체 (−0.3 ~ +0.4 m, 받침 0.1 m)를 지나는 구간을 넓게 검사하는 것으로 보인다 (소스를 읽은 것이 아니라 측정으로 추정).
  - **새 계산**: 지형만 직접 계산하고, 다른 물체 (차, 다른 엔진 바디)는 지형을 뺀 MuJoCo 레이캐스트에 그대로 맡겨 가까운 쪽을 쓴다.

    | | MuJoCo (`mj_multiRay`) | 새 계산 (`terrain_raycast`) |
    |---|---|---|
    | 볼 높이 범위 | heightfield에 선언한 범위 전체 (지형이 평평해도 같음) | 지금 지형의 실제 최저 ~ 최고 (차 시나리오 약 −1.5 ~ +9.5 cm) |
    | 검사하는 칸 | 그 범위를 지나는 구간을 넓게 (추정) | 실제 높이 범위 안 구간에서 광선이 실제로 지나는 칸만 차례로 (칸 따라가기, DDA) |
    | 멈추는 때 | 후보를 다 본 뒤 가장 가까운 것 (추정) | 처음 맞은 칸에서 |
    | 위로 가는 광선 | 비용이 든다 | 센서가 지형 최고점보다 높고 위로 가면 바로 "안 맞음" |
    | 계산 방식 | C, 광선 하나씩 | numpy, 광선 2904개를 한꺼번에 칸 한 걸음씩 |

    예: 센서 높이 0.24 m에서 5° 아래로 쏜 광선. MuJoCo는 −0.4 m 아래로 빠질 때까지 수평 약 7.3 m를 넓게 본다. 새 계산은 높이 9.5 cm에 닿는 1.66 m부터
    −1.5 cm 아래로 빠지는 2.9 m까지, 그 사이 광선이 지나는 약 30칸만 보고 맞으면 멈춘다.
  - **빨라진 이유는 numpy가 아니라 검사하는 칸 수다**: 계산 하나하나는 C가 numpy보다 빠르다. 같은 방법을 C로 짜면 더 빨라질 것이다.
  - **결과가 같다**: 지형 표면 (칸마다 삼각형 두 개)과 높이 값이 같다. 높이는 MuJoCo 그리기 모델의 `hfield_data` (float32)에서 읽어 MuJoCo가 쓰던 값 그대로다.
    비교 (같은 스캔을 둘 다로): `rough_rut` 스캔 61번 광선 14만 6천 개, 차 시나리오 지형 스캔 81번 광선 19만 6천 개에서 거리 차이 최대 0.001 mm 미만,
    맞음/안 맞음이 갈린 광선 0개. LiDAR를 쓰는 시험 (lidar, perception, render_stream, terrain_window)이 그대로 통과한다.

    | 지형 | MuJoCo | 새 계산 |
    |---|---|---|
    | 차 시나리오 (로봇만) | 108.6 ms/스캔 | **4.8 ms (22배)** |
    | `rough_rut` (요철 + 바퀴 자국, 높이 범위 약 11 cm) | 88.2 ms | 27.9 ms (3.2배) |

  - **광선이 맞는 환경은 MuJoCo 물리가 아니다**: 센서 렌더러는 중립 렌더 스트림 (장면 목록, 지형 패치, 바디 위치)만 받아 장면을 다시 만든다 (위 "구조").
    MuJoCo 모델은 그 장면을 담는 그릇이자 광선 계산기로만 빌려 쓰고, 로봇을 계산하는 물리 MuJoCo 모델과는 별개다. 그래서 Chrono의 HMMWV도 같은 장면에 들어간다.
    ```
    지형 원본 (Terrain Map Service, 맵 서버의 자국 포함)
      │ 중립 렌더 스트림
      ▼
    센서 렌더러 (viz/sensor_renderer.py)
      ├ TerrainGrid: 스트림으로 받은 지형 높이 (numpy, float64)
      └ 그리기 전용 MuJoCo 모델: 그 높이를 heightfield (float32)로, 로봇과 차를 mocap 메쉬로 담은 광선 계산용 장면 (물리 계산 없음)
    ```
  - **새 계산도 같은 그릇의 장면에 쏜다**: 바뀐 것은 계산 방법뿐이다.

    | | 장면 (무엇에 쏘나) | 계산 (어떻게 쏘나) |
    |---|---|---|
    | 예전 | 그릇 (그리기 전용 MuJoCo 모델) | 지형과 다른 물체 모두 MuJoCo `mj_multiRay` |
    | 지금, 지형 | 같은 그릇: `hfield_data` (높이)와 지형 창 위치를 그대로 읽는다 | `terrain_raycast` (numpy) |
    | 지금, 다른 물체 (차 등) | 같은 그릇 | MuJoCo `mj_multiRay` (지형만 뺀다) |

  - **무엇 때문에 빨라졌나** (정리): 같은 그릇 (MuJoCo 그리기 모델)에 담긴 같은 지형에 같은 광선을 쏘되, 검사량만 줄였다. 지형 창은 예전에도 있었으므로 이득은 그 뒤 단계에서 나온다.

    | 단계 | 예전 (MuJoCo) | 지금 | 속도에 기여 |
    |---|---|---|---|
    | ① 지형 창 (로봇 둘레 16 m × 16 m) | 있음 | 있음 | 차이 없음 |
    | ② 실제 지형 높이 범위로 구간 자르기 | 선언 범위 전체 (−0.4 ~ +0.4 m) | 실제 범위 (차 시나리오 약 11 cm) | **크다** |
    | ③ 투영이 지나는 칸만 차례로 (DDA) | 넓게 검사 (추정) | 지나는 칸만 | **크다** |
    | ④ 처음 맞은 칸에서 멈춤 | 후보를 다 본 뒤 (추정) | 바로 멈춤 | 보탬 |
    | ⑤ 위로 가는 광선 (약 13 %) | 비용이 든다 | 칸을 하나도 안 본다 (②의 결과) | 보탬 |

    광선 수 (2904개), 그릇의 높이 값, 삼각형 면, 최대 거리 (30 m)는 그대로라 결과가 같고, 차 시나리오에서 스캔 1회가 108.6 ms → 4.8 ms가 됐다.
  - **요약: 지형은 세 겹으로 좁혀 검사한다**
    1. **로봇 둘레 16 m × 16 m (지형 창)**: 세계 지도 중 LiDAR를 단 로봇 둘레 이 조각만 쓴다 (차 둘레가 아니다). 로봇이 창 중심에서 1 m 넘게 멀어지면 창이 따라간다.
    2. **그 안에서 광선이 지형 높이 범위 안에 있는 구간만**: 지금 창의 최고 ~ 최저 높이 사이 (차 시나리오 약 11 cm 두께. 5° 아래 광선이면 1.66 ~ 2.9 m).
    3. **그 구간에서 광선이 실제로 지나는 칸만 (DDA)**: 칸마다 삼각형 두 개와 부딪히는지 보고, 처음 부딪히면 멈춘다.

    지형이 아닌 물체 (HMMWV 등)는 이 좁히기와 상관없이 MuJoCo가 최대 거리 30 m 안에서 검사해, 지형 창 밖의 차도 보인다.
    다만 별도 프로세스로 도는 `vehicles` 차는 아직 로봇 LiDAR 장면에 들어가지 않는다 (아래 "시나리오에서 차 여러 대 돌리기"의 한계).
  - **광선 수는 그대로, 광선마다 보는 구간과 칸이 준다**: 한 번에 2904개를 다 쏘고 점군 크기도 같다. 두 단계로 줄인다.
    1. **구간 자르기**: 광선을 `점 = 원점 + t × 방향`으로 두고, 높이가 지금 지형 창의 최고 높이와 최저 높이가 되는 t (`t = (h − 원점 z) / 방향 z`),
       지형 창의 x, y 경계, 최대 거리 (30 m)로 잘라 겹치는 `[ta, tb]`만 남긴다. 위로 가는 광선 (약 13 %)은 최고 높이에 닿지 않아 구간이 비고 칸을 하나도 보지 않는다.
    2. **지나는 칸만 따라가기** (DDA, Amanatides-Woo): `ta` 지점의 칸에서 시작해, 다음 x 칸 경계와 다음 y 칸 경계까지의 t 중 가까운 쪽으로 한 칸씩 간다
       (경계 간격은 `칸 크기 / |방향 x|`로 일정해 더하기만 한다). 칸마다 삼각형 두 개와의 교점을 보고 (Moller-Trumbore), 맞으면 멈추고 `tb`를 지나거나 창 밖이면 안 맞음이다.
       광선 2904개를 numpy로 한꺼번에 한 칸씩 진행하고 끝난 광선은 뺀다 (차 시나리오는 74번 반복에 모두 끝났다).
  - **DDA (칸 따라가기)란**: 직선이 격자를 지날 때 지나는 칸을 순서대로, 하나도 빠뜨리지 않고 찾는 방법이다. 이름 (Digital Differential Analyzer)은
    옛날 선 그리기 장치에서 왔고, 광선 계산에 쓰는 꼴은 Amanatides와 Woo (1987)가 정리했다. 땅은 5 cm 칸 격자이고, 광선이 실제로 지나는 칸만 알면 그 칸의 삼각형만 보면 된다.
    ```
     y
     ↑  ┌───┬───┬───┬───┬───┐
        │   │   │   │ ⑤ │ ⑥→ 광선이 지나는 칸만 차례로
        ├───┼───┼───┼───┼───┤
        │   │ ② │ ③ │ ④ │   │
        ├───┼───┼───┼───┼───┤
        │ ① │   │   │   │   │      ← 그 밖의 칸은 보지 않는다
        └───┴───┴───┴───┴───┘ → x
       ↗ 광선 시작
    ```
    1. 시작 칸: 구간 시작점 `ta`가 들어 있는 칸.
    2. 다음 세로 경계 (x 방향)까지의 t와 다음 가로 경계 (y 방향)까지의 t를 구한다 (t = 원점에서의 거리).
    3. 더 가까운 경계를 넘어 옆 칸으로 간다 (x 경계가 가까우면 좌우 칸, y 경계가 가까우면 위아래 칸).
    4. 넘은 쪽의 "다음 경계까지 t"에 경계 간격을 더한다. 간격은 `칸 크기 / |방향 x|`, `칸 크기 / |방향 y|`로 늘 같아 더하기만 하면 된다.
    5. 칸마다 삼각형 두 개와의 교점을 보고, 맞으면 멈춘다. 구간 끝 `tb`를 넘거나 지형 창 밖이면 안 맞음.

    숫자 예 (칸 5 cm, 광선의 수평 방향이 x 0.8, y 0.6): x 경계 간격 0.05 / 0.8 = 0.0625 m, y 경계 간격 0.05 / 0.6 = 0.083 m.
    다음 경계까지 x 0.0625 < y 0.083 → 오른쪽 칸 (x는 0.125로). 이제 y 0.083 < x 0.125 → 위 칸 (y는 0.167로). 이제 x 0.125 < y 0.167 → 오른쪽 칸 …
    비교와 더하기만으로 지나는 칸이 차례로 나온다.
    - 지나는 칸만 보고, 하나도 빠뜨리지 않는다 (광선을 일정 간격으로 찍어 보는 방식은 모서리를 살짝 스치는 칸을 놓칠 수 있다).
    - 가까운 칸부터 보므로 처음 맞은 칸이 곧 가장 가까운 교점이다. 그래서 바로 멈춘다.
    - 한 걸음이 비교 하나와 더하기 하나라 싸다. 이 걸음을 광선 2904개에 대해 numpy로 동시에 한 걸음씩 진행하고, 끝난 광선은 뺀다.
  - **"광선이 지나는 칸"의 뜻**: 광선을 땅 위에 수직으로 내려 그린 선 (투영)이 지나는 칸이다. 광선은 그 칸들 위 공중을 지나가고, 실제로 땅에 부딪히는지는 칸마다 삼각형 검사를 해 봐야 안다.
    ```
     높이
      │  광선 ╲
      │        ╲                 hmax ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ (지형 최고 높이)
      │         ╲ ┆ 검사 시작
      │          ╲┆   공중을 지남 (안 맞음)
      │    ▁▁▂▃▂▁▁╲▁▁▂▂▁▁▁▁        ← 지면
      │            ✕ 여기서 처음 지면 아래로 → 맞음, 멈춤
      │                            hmin ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ (지형 최저 높이)
      └──────────────────────────── 수평 거리
            ① ② ③ ④ ⑤ ⑥             ← 투영이 지나는 칸들
    ```
    - 광선이 `hmax`보다 높은 동안은 어느 칸 위든 땅보다 높아 부딪힐 수 없으므로 칸을 보지 않는다 (구간 자르기).
    - 높이 범위 안에서는 투영이 지나는 칸을 가까운 것부터 본다. 대부분은 광선이 그 칸의 지면보다 높아 안 맞음이고, 처음으로 지면 아래로 내려가는 칸에서 교점이 생겨 멈춘다.
      가까운 칸부터 보므로 처음 맞은 칸이 곧 실제로 부딪히는 곳이고, 그 너머는 볼 필요가 없다.
    - `hmin` 아래까지 가도록 안 맞는 것은 광선이 칸 모서리 틈으로 빠진 경우뿐이라, 삼각형 검사의 모서리 판정을 아주 조금 (1e-9) 넓혔다. MuJoCo와 비교에서 맞음/안 맞음이 갈린 광선은 0개였다.
  - **칸마다 삼각형 두 개인 이유**: 높이 지도는 5 cm 격자의 꼭짓점마다 높이 하나를 적은 것이라, 칸 하나에는 꼭짓점 네 개가 있고 칸 안쪽은 이어서 면을 만들어야 한다.
    ```
     h01 ●───────● h11
         │     ╱ │
         │  ②╱   │      한 칸 = 꼭짓점 4개
         │ ╱  ①  │      대각선으로 나눠 삼각형 ① (00, 10, 11), ② (00, 11, 01)
     h00 ●───────● h10
    ```
    - 점 세 개는 언제나 평평한 면 하나지만 점 네 개는 보통 한 평면에 있지 않다 (예: 바퀴 자국 가장자리에서 한 꼭짓점만 3 cm 낮으면 비틀린다).
      대각선으로 잘라 평평한 삼각형 둘로 만들면 칸 안 어디서나 높이가 하나로 정해지고 이웃 칸과도 틈 없이 이어진다.
    - 광선과 평평한 삼각형의 교점은 바로 구하는 식 (Moller-Trumbore)이 있다. 네 점을 곡면 (쌍선형 면)으로 이으면 2차 방정식을 풀어야 한다.
    - MuJoCo도 heightfield를 칸마다 삼각형 두 개로 다룬다. 새 계산은 같은 대각선으로 나눠 0.001 mm 안으로 같았다. 반대 대각선이면 비틀린 칸에서 높이가 조금 달라진다
      (`test_lidar`의 면 검사는 두 대각선 중 가까운 면에서 1 mm 안인지를 본다).
    - 광선이 한 칸을 지날 때 두 삼각형 모두와 교점을 구하고 맞은 것 중 가까운 쪽을 쓴다. 두 삼각형이 칸을 나눠 가지므로 칸 안에서 맞았다면 둘 중 하나에서 반드시 맞는다.
  - **최대 거리**: 명세 `range_max` 30 m를 그대로 쓴다. 지형은 구간 끝 `tb`를 30 m, 지형 창 경계 (옆 약 8 m, 대각선 약 11 m), 지형 최저 높이 아래로 빠지는 곳 중
    가장 짧은 것으로 정해 실제로는 훨씬 앞에서 끝난다. 차 같은 다른 물체는 MuJoCo에 30 m를 그대로 넘겨, 지형 창 밖의 차도 30 m 안이면 맞는다.
    5 cm (`range_min`)보다 가까운 점은 예전처럼 센서 모델 (`sensors/lidar.py`)이 뺀다.
  - **지형 창**: 거리 제한이 아니라 땅의 범위다. 센서 렌더러는 세계 지도 전체가 아니라 로봇 둘레 정사각형 (반폭 8 m = 16 m × 16 m, 5 cm 칸이면 321 × 321칸)만 그릇에 담고,
    로봇이 창 중심에서 1 m 넘게 멀어지면 1 m 단위로 옮긴다 (세계 지도가 커져도 그릇 크기는 같다). `range_min` (0.05 m), `range_max` (30 m)는 광선 하나의 거리 제한이고,
    창 밖으로 나간 광선은 지형에 안 맞음이다. 그래서 명세 최대 거리는 30 m지만 맞은 지형 거리는 최대 6.7 m였다.
  - **실시간 배율** (2026-11-17, `scenarios/two_cars_map.yaml`):

    | | 예전 | 지금 |
    |---|---|---|
    | 로봇만 (차를 뺀 같은 시나리오), 최대 속도 | 0.76배 (42초를 55.5초에) | **3.22배 (13.0초)** |
    | 차 두 대와 실시간 | 0.73 ~ 0.74배, 로봇 늦음 최대 15 ~ 17초 | **1.0배, 로봇 늦음 최대 0.086초** |
    | 차 두 대와 실시간, 렌더 스트림 `--ros2` | 0.66배, 늦음 약 22초 | **1.0배, 0.093초** |

    LiDAR를 쓰는 시험 (lidar, perception, render_stream, terrain_window, rt_core, ros_equivalence, dis_console)이 모두 통과한다.
  - **높이를 어디서 읽나**: 지금은 그릇 (MuJoCo 모델의 `hfield_data`)에서 읽어 MuJoCo와 똑같은 결과를 낸다. 스트림의 `TerrainGrid`에서 바로 읽으면
    지형 광선 계산에 MuJoCo가 필요 없어 문서 §8의 "센서 로직은 엔진 밖, 엔진은 레이캐스트만"에 더 가깝지만, float32 반올림만큼 (약 0.01 mm) 지금과 결과가 달라진다.
  - **약점**: 지형 높이 범위가 넓으면 따라갈 칸이 늘어 느려진다 (`rough_rut` 3.2배). 계단처럼 높이차가 큰 지형에서는 더 줄어든다.
    칸을 묶은 덩어리마다 최고 높이를 미리 구해 광선이 그 위로 지나가면 덩어리째 건너뛰면 줄일 수 있다 (만들지 않았다).

## 지형 인지 보행: LiDAR 높이 지도로 디딜 곳 고르기

```bash
python -m sim.runner scenarios/vehicle_crossing.yaml --set controller.perception.sensor=front_lidar                   # 같은 프로세스
python -m sim.runner scenarios/vehicle_crossing.yaml --set controller.perception.sensor=front_lidar --controller-node --rviz  # ROS 노드
python -m sim.sweep scenarios/vehicle_crossing.yaml --param seed --values 1 2 3 4 5 --set controller.perception.sensor=front_lidar
python conformance/test_perception.py
```

규칙 기반 트롯에 지형 인지를 붙였다 (`control/terrain_map.py`, `control/foothold.py`, `control/trot.py`). 모두 알고리즘 쪽이며 참값을 모른다.
켜기: 시나리오 `controller.perception: {sensor: front_lidar}` 또는 `--set controller.perception.sensor=front_lidar` (센서는 자동으로 켜진다).
세부 값(`perception.foothold.*`, `perception.map.*`)도 `--set`으로 바꿀 수 있다. 끄면 이전 트롯과 비트 단위로 같다.

### 작동 구조

20 ms마다 한 번 도는 반복 루프다. 이 안에서 쓰는 값은 모두 로봇이 스스로 아는 값(측정값과 추정값)뿐이다.

```
[입력: 로봇 쪽]                [보행 알고리즘 control/: 20 ms마다]                        [출력]
로봇 상태(관절, IMU, 발 힘) ──▶ ① 상태 추정 ──▶ ② 지도 관리 ──▶ ③ 보행 시계
LiDAR 점군(센서 좌표, 10 Hz) ─────────────────▶   (높이 지도)         │
운용자 명령(속도, 회전) ──────────────────────────────────────────────▶│
                                                                      ▼
                           ④ 디딜 곳 고르기 (공중인 발) ──▶ ⑤ 발 궤적 ──▶ ⑥ 관절 각도 ──▶ 관절 명령
```

**① 상태 추정** (`estimator.py`)
- 자세는 IMU 출력, 속도는 다리 주행거리계(디딘 발은 미끄러지지 않는다고 보고 관절 속도로 몸통 속도를 역산)로 구한다.
- **주행거리 위치(odom)**는 출발점이 원점이고 시간이 지나며 조금씩 틀어진다. 높이 지도는 이 좌표계에 쌓는다.
  - 수평(x, y)은 그 속도를 적분한다. IMU 방향 표류(0.05°/s)만큼 옆으로 틀어진다 (평지 60초, 21 m 보행에 옆 0.6 m).
  - 높이(z)는 **디딘 발에 묶는다**: 발이 닿은 순간 접촉점 높이를 기억하고, 몸통 높이 = 기억한 접촉점 높이 - 다리 기구학 높이.
    처음에는 속도를 적분했는데 작은 치우침이 쌓여 같은 보행에 +0.28 m 표류했다 (RViz에서 지도가 떠올라 로봇이 지도 상자에 파묻혀 보였다).
    발에 묶은 뒤 -0.11 m이고 40초 이후로는 더 늘지 않았다. rut_crossing 8개 시드: 이전 6개, 바꾼 뒤 7개가 두 자국을 깨끗이 통과
    (각각 다른 시드 1~2개가 첫 자국 근처에서 막힘. 넘어짐 없음), rough_rut 5개 시드 차이 없음.
  - 새로 디딘 발의 높이는 다리 길이 대신 **최근 디딘 다른 발과의 LiDAR 지도 높이 차**로 잇는다 (2026-12-09, 무른 흙에서 발이
    빠져 추정이 계단처럼 올라가던 문제. 아래 "무른 흙에서 높이 추정이 계단처럼 올라갔다").

**② 높이 지도** (`terrain_map.py`, elevation map)
- LiDAR 점(센서 좌표)을 스캔 시점의 추정 자세로 odom 좌표에 옮기고, 4 cm 칸마다 떨어진 점들의 평균 높이를 저장한다.
- 새 값이 이전 값과 비슷하면 평균을 내고, 4 cm 넘게 다르면 지형이 바뀐 것(새 바퀴 자국, 차량 통과)으로 보고 새 값으로 바꾼다.
- 지도는 로봇 주변 4 m × 4 m이고 로봇을 따라 움직인다.
- 앞쪽 LiDAR는 발밑을 못 본다. 앞에서 미리 본 지면을 지도가 **기억**했다가, 로봇이 그 위를 걸어갈 때 쓴다.
- 스캔은 찍힌 시각의 추정 자세로 넣고 찍힌 **다음** 제어 주기부터 쓴다. 그래서 ROS로 받을 때 상태와 점군 도착 순서가 바뀌어도
  같은 프로세스 실행과 결과가 같다 (`test_ros_equivalence.py`). 별도 노드는 `/sensors/front_lidar/points`를 구독하며 TF의 센서 참 자세는 쓰지 않는다.

**③ 보행 시계** (`clock.py`, 기존 트롯)
- 대각선 다리 쌍(왼앞+오른뒤, 오른앞+왼뒤)이 0.36초 주기로 번갈아 움직인다. 한 주기 안에서 각 다리는 앞 절반은 딛고(지지), 뒤 절반은 공중(스윙)이다.
- 보폭은 명령 속도로 정하고, 실제 속도와의 차이로 보정한다.
- 지형 인지를 켜면 보정한 걸음 속도에 상한(명령 × 1.5 + 0.05 m/s)이 걸린다. 아래 "보행기가 자국을 넘게" 참고.

**④ 디딜 곳 고르기** (`foothold.py`, 발이 공중에 있는 동안만)
1. 착지 위치 예측: 지금 몸통 위치 + 남은 스윙 시간 동안 몸통이 갈 거리 + 반 보폭 = 원래 디딜 위치.
2. 후보: 그 위치에서 앞뒤 ±6 cm 안의 7개 지점.
3. 후보마다 비용:
   - **모서리**: 1~2칸 옆과의 높이 차. **1.5 cm 이하는 무시**한다 (거리 잡음, 발자국).
   - **옮긴 거리**: 원래 위치에서 멀수록 조금 벌점.
   - **모르는 칸**: 벌점.
   - **깊이 자체는 벌점이 아니다**: 바퀴 자국 바닥은 좋은 자리, 벽 근처는 나쁜 자리다.
4. 비용이 가장 낮은 후보를 고른다. 스윙의 70%까지는 계속 다시 고르고 그 뒤로 고정한다. 직전 선택을 유지하면 비용을 조금 깎아
   선택이 오락가락하지 않게 한다.

**⑤ 발 궤적** (`trot.py`)
- 앞뒤: 발을 든 자리에서 고른 자리까지 부드럽게 옮긴다.
- 높이:
  - 각 발은 **고른 자리의 지면 높이**까지 내린다.
  - 몸통 높이는 **네 발 지면 높이의 평균**을 천천히 따라간다. 한 발이 자국 안에 있으면 그 다리를 더 뻗고 몸통은 거의 수평을 유지한다.
  - 올라갈 때는 스윙 앞 절반에 목표 높이까지 올리고, 내려갈 때는 뒤 절반에 내린다 (발끝이 벽에 걸리지 않게).
  - 두 끝 사이에 **양쪽 끝보다 2 cm 넘게 높은 턱**이 있으면 그만큼 발을 더 든다.
- 몸통 기울기: 다리 길이를 조절해 몸통을 수평으로 맞추는 기존 보정은 그대로다.

**⑥ 관절 각도**
- 다리 역기구학으로 발 목표 위치를 고관절·허벅지·무릎 각도로 바꾼다.
- 목표 각도와 PD 게인을 관절 명령(`/robot/low_cmd`)으로 보낸다. 로봇 쪽은 한 주기(20 ms) 뒤에 실행한다.

**설계 원칙**
- **참값을 모름**: 알고리즘은 실제 지형이나 실제 위치를 보지 않는다. 추정이 틀어지면 지도도 같이 틀어진다 (실제 로봇과 같은 조건).
- **끄면 원래대로**: 인지 기능을 끄면 모든 값이 원래 트롯과 비트 단위로 같다.
- **어느 쪽이든 같은 결과**: 같은 프로세스로 돌리든 ROS 노드로 돌리든 결과가 소수 셋째 자리까지 같다.

### 보행기가 자국을 넘게: 걸음 속도 상한 (2026-12-05)

```bash
python conformance/probe_rut_crossing.py --out runs/probe_rut_crossing/mine.jsonl                    # 48번 (약 5분, 프로세스 2개)
python conformance/probe_rut_crossing.py --out runs/probe_rut_crossing/mine.jsonl                    # 중간에 끊겼으면 같은 명령: 끝난 실행은 건너뛴다
python conformance/probe_rut_crossing.py --set controller.velocity_cap=0                              # 상한 끄고 비교
python conformance/probe_rut_crossing.py --set 'controller.perception.stuck_recovery={}'              # 멈춤 복구 켜고 비교 (기본 끔)
python conformance/probe_rut_crossing.py --depth 0.05 --vx 0.25 --angle 75 --t0 1.0 1.03 --detail    # 다리별 기록
```

**시험대** (`conformance/probe_rut_crossing.py`): 차 없이 평지에 상자 모양 자국(평평한 바닥, 가파른 벽) 네 줄
(x 2.2, 3.8, 5.4, 7.0 m, 폭 25 cm)을 두고, 지형 인지를 켠 채 x 8 m까지 걷는다 (lockstep, 같은 조건이면 같은 결과).
조건은 자국 깊이 (3, 5 cm), 명령 속도 (0.25, 0.35 m/s), 자국 각도 (90°, 75°), 출발 시각 (걸음 위상이 자국에 닿는 순간을 바꾼다)이다.
결과는 건넘, 넘어짐, 멈춤 중 하나다. 멈춤 판정은 처음에 "3초 동안 5 cm도 못 감"이었고, 멈춤 복구를 시험하면서
"가장 멀리 간 x가 15초 동안 5 cm도 늘지 않음"으로 바꿨다 (아래 "판정 기준을 바꾸니").
- 실행마다 새 프로세스를 쓰고 (약 0.6 GB), 여유 메모리가 1 GB 밑이면 남은 실행을 멈춘다 (`--min-mem-mb`).
  이 PC는 긴 비교 중 두 번 멈췄다 (스왑 없음, 원인 미확인). `--out` 파일이 있으면 끝난 실행은 건너뛰고 이어 돌린다.

**무엇이 문제였나** (다리별 기록과 오프스크린 화면으로 확인)
1. 뒷발 하나가 자국 바닥, 앞쪽 벽 바로 앞에 딛는다.
2. 다음 스윙에서 그 발이 들리면서 동시에 앞으로 나가다 벽 면에 부딪혀 자국 안으로 도로 떨어진다.
3. 몸은 앞으로 못 나가는데, 트롯의 속도 되먹임(P 2, I 2)은 "명령보다 느리다"고 보고 보폭을 계속 키운다.
   명령 0.25 m/s에 걸음 속도가 1 m/s 상한까지 올라가고, 디딜 목표가 든 자리 앞 15 cm에서 37 cm까지 멀어진다.
4. 다리가 닿지 못할 곳을 겨누니 뒷다리가 뒤로 뻗친 채 몸이 멈춘다 (대부분 "멈춤", 가끔 넘어짐).

**고친 것**: 되먹임으로 보정한 걸음 속도를 `|명령| × velocity_cap + 0.05 m/s`로 자른다 (`control/trot.py`).
막혔을 때 무리하게 보폭을 키우지 않고 같은 보폭으로 계속 디뎌 보다가 넘어간다.
- 기본값: **지형 인지를 켜면 1.5, 끄면 없음**. 평지 시나리오(지형 인지 꺼짐)는 이전과 비트 단위로 같다.
- 시나리오 `controller.velocity_cap: 2.0`처럼 바꾸거나, `0`(또는 `null`)으로 끌 수 있다.

**결과** (3초 판정. 각 120번: 깊이 2 × 속도 2 × 각도 2 × 출발 시각 15. 실행마다 결과가 크게 흔들려 48번으로는 ±4번이 우연이라 120번으로 비교)

| 걸음 속도 상한 | 건넘 | 멈춤 | 넘어짐 |
|---|---|---|---|
| 없음 (이전) | 77 (64 %) | 37 | 6 |
| **명령 × 1.5 + 0.05** | **102 (85 %)** | 18 | **0** |
| 명령 × 1.75 + 0.05 | 94 (78 %) | 26 | 0 |

48번 예비 비교: 상한 1.25는 18 / 48로 오히려 나빴다 (평소 보정 여유까지 막아 출발과 자국 직후 따라잡기가 안 됨). 2.0은 33 / 48, 되먹임 I를 0으로 하면 12 / 48.

**판정 기준을 바꾸니** (15초 판정, 상한 1.5, 120번): 건넘 107, 넘어짐 6, 멈춤·시간 초과 7.
3초 판정의 "멈춤" 18번 가운데 5번은 더 기다리니 건넜고, 6번은 버둥대다 결국 넘어졌다. 그래서 위 표의 **"넘어짐 0"은 3초에서
끊었기 때문**이고, 상한이 넘어짐을 없앤 것은 아니다. 그래도 건넘은 늘었다 (3초 판정 기준 77 -> 102).
상한 없이 15초 판정으로 다시 잰 것은 아직 없다.

조건별 (상한 1.5, 3초 판정, 15번 중 건넘):

| | 90° | 75° |
|---|---|---|
| 3 cm, 0.25 m/s | 12 | 11 |
| 3 cm, 0.35 m/s | 13 | 15 |
| 5 cm, 0.25 m/s | 14 | **8** |
| 5 cm, 0.35 m/s | 15 | 14 |

**해 보고 버린 것** (모두 같은 시험대에서 비슷하거나 나빠서 되돌림)
- 디딜 곳 고르기에서 뒤로 옮기는 후보에 벌점 / 뒤로 옮기는 거리 제한: 효과 없거나 나빠짐.
- 앞에 벽이 있는 후보에 벌점: 효과 없거나 나빠짐.
- 먼저 들고 나서 앞으로 옮기는 스윙 (여러 형태, 벽 근처에서만 켜기 포함): 효과 없거나 나빠짐.
- 발을 더 높이 들기 (swing_height): 평지 걸음이 무너졌다.
- 뒷발이 늦으면 몸을 늦추기: 몸이 늦으면 다시 보폭이 줄어드는 되먹임 고리가 생겨 평지에서도 멈췄다.
- 지형 인지 없이 걷기 (비교용): 13 / 48. 지형 인지 자체는 도움이 된다.

**차 시나리오에서** (`two_cars_cross`, 실시간이라 같은 시드도 결과가 다르다. 시드 5 고정 5번씩 + 상한 켜고 시드 1~5):

| | 실행 | 다 건넘 | 멈춤 (x 약 10 m, 두 번째 자국 근처) | 넘어짐 |
|---|---|---|---|---|
| 상한 없음 | 5 | 2 | 0 | 3 (자국에서 2, 건넌 뒤 x 20 m에서 1) |
| 상한 1.5 | 10 | 8 | 2 | 0 |

이 실행들에서는 넘어짐이 없었고, 가끔 자국 앞에서 서 버렸다 (실행 수가 적어 시험대의 넘어짐 6 / 120을 볼 만큼은 아니다).

이 시점의 남은 약점 (아래 "진짜 원인"에서 대부분 고침): 5 cm 자국을 느리게 (0.25 m/s) 비스듬히 (75°) 건너기는 15번 중 8번,
자국 앞에서 버둥대다 멈추거나 넘어짐 (시험대 15초 판정 13 / 120, 차 시나리오 2 / 10).

결과 파일: `runs/probe_rut_crossing/big_*.jsonl` (3초 판정), `rec_on.jsonl`, `rec_off.jsonl` (15초 판정), `runs/sweep_two_cars_cross_20261205_*.csv`.

### 진짜 원인: 벽에 걸친 지도 칸을 평평한 자리로 봤다 (2026-12-06)

**실패는 모두 자국에서 몸이 홱 돌면서 시작했다.** 15초 판정 120번 (상한 1.5) 중 실패 13번과 건넌 14번의 추정 방위 기록:

| | 실행 | 1초 사이 가장 크게 돈 각도 |
|---|---|---|
| 실패 | 13 | 모두 36~61° (모두 자국 위: x 2.4, 4.0, 4.5, 5.6, 7.2 m 부근) |
| 건넘 | 14 | 13번은 4~15°, 버둥대다 건넌 1번만 36° |

몸이 돌아간 뒤에는 방위 유지가 원래 방향 (0°)으로 되돌리지 못하고, 자국을 따라 비스듬히 버둥대다 멈추거나 넘어졌다.

**어떻게 도나** (3 cm 자국, 0.35 m/s, 90°, 출발 1.0초를 0.06초 간격으로 추적)
1. 뒷발 (왼쪽 뒤) 하나가 자국 안, 먼 쪽 벽에서 3 cm 안쪽에 딛는데 **바닥에 닿지 않고 떠 있다** (발 높이가 바닥보다 1~2 cm 위, 접촉 없음).
2. 디뎌야 할 두 발 중 대각선 반대 발 (오른쪽 앞) 하나로만 버틴다.
3. 그 반 주기마다 몸이 초당 80~100°로 돈다 (반대 반 주기에는 -20~-40°/s로 조금만 되돌아옴). 1초 만에 0° -> 50°.

**왜 떠 있나: 지도는 정확한데 칸이 벽에 걸친다**

| x (m) | 2.07 | 2.11 | 2.15 ~ 2.27 | 2.31 | 2.35 |
|---|---|---|---|---|---|
| 실제 깊이 (cm) | 0 | -3 | -3 | -3 (벽 2.325 바로 앞) | 0 |
| 지도 깊이 (cm) | -1.6 | -2.4 ~ -2.7 | -2.8 ~ -3.5 | **-1.5 ~ -1.7** | -0.2 |

- 지도 (4 cm 칸)는 자국 바닥 깊이를 제대로 안다. 앞에서 비스듬히 봐서 바닥이 가려진다는 짐작은 틀렸다.
- 다만 벽이 지나는 칸에는 벽 위 (0)와 바닥 (-3)의 점이 섞여 중간 높이 (-1.5 cm)가 들어간다.
- 디딜 곳 고르기는 "가운데 칸과 바로 옆 칸의 높이 차"로 모서리를 찾고, 1.5 cm 이하는 잡음으로 무시한다 (`edge_deadband`).
  벽에 걸친 칸은 양옆과 1.5 cm씩만 달라 (3 cm 벽이 1.5 cm 계단 두 개로 쪼개짐) **모서리 벌점이 거의 0**이었다.
- 그래서 발이 그 칸을 골라 -1.5 cm까지만 내리고 실제 바닥 (-3 cm) 위에 떴다.

**고친 것** (`control/foothold.py` 한 줄): 바로 옆 칸 모서리 값을 "가운데와의 최대 차"에서 **"옆 칸들 중 가장 높은 칸 - 가장 낮은 칸"**으로.
벽에 걸친 칸은 3 cm 차가 그대로 드러나 피한다. 자국 바닥 가운데나 평지 쪽 칸은 옆 칸 차가 1.5 cm 이하라 전과 같다.

**결과** (15초 판정, 120번, 상한 1.5, 멈춤 복구 끔)

| | 건넘 | 넘어짐 | 멈춤·시간 초과 |
|---|---|---|---|
| 고치기 전 | 107 (89 %) | 6 | 7 |
| **고친 뒤** | **117 (98 %)** | 3 | **0** |

- 고치기 전 실패 13번은 모두 건넜고, 고치기 전에 건넜던 3번이 넘어졌다 (셋 다 5 cm, 0.25 m/s, 75°).
- 조건 8개 중 7개가 15 / 15. 5 cm, 0.25 m/s, 75°는 8 -> 12 / 15.
- 차 시나리오 `two_cars_cross` (실시간, 시드 1~5): 5번 모두 넘어지지 않고 자국 네 줄을 다 건넜다 (14.2~15.9 m).
  처음 돌린 판은 Chrome 탭 (메모리 1.9 GB, CPU 40 %)과 자동 업데이트가 겹쳐 늦은 제어 주기가 625번까지 나왔고 시드 3이 넘어졌다.
  탭을 닫고 다시 돌린 결과다 (늦은 제어 주기 16~371번, 자동 업데이트는 계속 돎).
- 결과 파일: `runs/probe_rut_crossing/edge_range.jsonl`, `runs/sweep_two_cars_cross_20261206_*.csv`.

**함께 해 본 것**
- LiDAR로 실제 이동 재기 (스캔끼리, 스캔과 2초 전 지도 맞추기): 자국이 가까이 보일 때만 맞고, 평지나 먼 자국에서는 엉뚱한 값.
  앞쪽 LiDAR는 늘 처음 보는 땅을 보고, 1 m 밖은 줄 간격이 듬성하다 (24줄, 1.08 m 다음 줄이 1.45 m).
- 디딜 발이 안 닿으면 닿을 때까지 더 내리기: 평지에서도 넘어져 되돌림. 정상 걸음에서도 발 접촉 신호 (발 힘 20 N 이상)가
  자주 깜빡여 (디딘 두 발 중 하나만 닿음으로 잡히는 순간이 많다) 멀쩡한 발까지 내렸고 그 값이 걸음마다 쌓였다.

**남은 약점**: 5 cm 자국을 느리게 (0.25 m/s) 비스듬히 (75°) 건너기 15번 중 12번 (넘어짐 3).

**남은 약점을 더 봤다 (2026-12-09, 여기서 멈춤)**
- 넘어진 3번도 몸이 홱 돌며 (1초에 48~69°) 넘어졌다. 이번에는 발이 뜬 것이 아니라 **모서리 끝에 디뎌 미끄러졌다**:
  1. 75° 자국이라 두 뒷발이 다른 때 자국을 나온다. 오른쪽 뒷발은 이미 나왔고 왼쪽 뒷발은 5 cm 자국 바닥에 남았다.
  2. 느린 걸음은 한 걸음이 9 cm (0.25 m/s × 0.36 s)뿐이라 다음 원래 자리가 벽 안쪽 2.6 cm (벽 바로 앞)였다.
  3. 디딜 곳 고르기는 앞뒤 ±6 cm까지만 옮겨, 고른 곳이 벽 위 모서리 끝 (벽선에서 2.6 cm)이었다. 발은 2.2 cm에 디뎠다 (발 반지름 약 2 cm).
  4. 디딘 채 몸을 밀자 발이 뒤로 미끄러져 (벽선 기준 +2.2 -> +1.0 -> +0.1 -> -0.8 cm) 자국으로 빠지고, 몸이 돌며 넘어졌다.
- 해 본 것 (모두 되돌림):

  | 방법 | 결과 (같은 조건) |
  |---|---|
  | 늘 더 멀리 옮김 (`max_shift` 8 cm / 10 cm) | 15번 중 9 / 11 (기준 12) |
  | 보통 후보가 모두 나쁠 때만 (비용 > 0.15) 앞 12 cm, 뒤 10 cm까지 봄 | 15번 중 11, **45번 중 33 (기준 39)** |

  마지막 방법은 겨냥한 두 출발 시각은 고쳤지만 다른 출발 시각의 실패가 두 배가 됐다. 15번만 보면 "고친 것 같다"고 속기 쉬웠다.
- 출발 시각 45개 (1.00 ~ 1.44 s, 0.01 s 간격)에서 지금 보행기는 **39 / 45 (87 %)**. 다만 제어 주기가 0.02 s라 이웃한 두 출발 시각
  (예: 1.05와 1.06)은 결과가 같다. 실제로 다른 경우는 약 23개이니 출발 시각은 0.02 s 간격으로 잡는다.
- 구조적인 까닭: 걸음 주기 (0.36 s)가 고정이라 느릴수록 한 걸음이 짧고, 뒷발이 벽 앞이나 모서리 끝에 떨어지는 일이 걸음 박자에 따라 생긴다.
  디딜 곳을 조금 옮기면 다른 박자에서 또 생긴다. 같은 자국을 0.35 m/s (한 걸음 12.6 cm)로 건너면 15 / 15다.
- 남겨 둔 아이디어: 자국이 보일 때 같은 속도로 걸음 주기만 늘려 (0.36 -> 약 0.45 s) 한 걸음을 키우기. 보행 주기라는 기본 구조를
  건드려 이번에는 하지 않았다. 결과 파일: `runs/probe_rut_crossing/weak45_off.jsonl`, `weak45_far.jsonl`.

### 2026-12-06 작업 정리: 무엇을 했고 무슨 뜻인가

**한 일 (순서대로)**
1. 어제 만든 멈춤 복구가 거의 안 켜지는 까닭을 이어서 봤다. 미끄러지면 다리 주행거리가 "나아간다"고 착각하므로,
   LiDAR로 실제 이동을 재려 했다 (스캔끼리, 스캔과 지도). 자국이 가까이 보일 때만 맞아 쓰지 않았다.
2. 대신 "2초 동안 명령한 거리의 절반도 못 감"이 실패와 성공을 잘 가른다는 것을 기록으로 확인하고 알아채기를 바꿨다.
   이제 복구가 켜지지만 어려운 경우를 건너게 하지는 못했다.
3. 실패 13번과 성공 14번의 방위 기록을 비교하다 **실패는 모두 자국에서 몸이 홱 도는 것 (1초에 36~61°)으로 시작**한다는 것을 찾았다.
4. 그 순간을 0.06초 간격으로 추적해 **뒷발이 자국 안에서 바닥에 닿지 않고 떠 있다**는 것을 찾았다.
5. "지도가 바닥을 얕게 본다"고 짐작했지만 지도를 실제와 비교해 보니 지도는 정확했다. 문제는 **벽에 걸친 지도 칸 (중간 높이)을
   디딜 곳 고르기가 평평한 자리로 본 것**이었다. "닿을 때까지 발 더 내리기"도 해 봤지만 발 접촉 신호가 깜빡여 평지에서 넘어졌다 (되돌림).
6. `control/foothold.py` 한 줄 (옆 칸 모서리 값 = 가장 높은 칸 - 가장 낮은 칸)로 고쳤다. 시험대 107 -> **117 / 120**, 멈춤 0,
   차 시나리오 5 / 5. 멈춤 복구는 켜도 나아지지 않아 (116) 기본으로 끄고 선택 기능으로 남겼다.
7. 기존 시험을 다시 돌렸다. `test_rt_core.py`를 통째로 돌릴 때만 실패하는 시험 하나 (`test_dis_chrono_realtime_on_rt_core`)는
   이번 변경 전 (HEAD)에서도 같아 원래 있던 문제로 남겼다 (따로 돌리면 통과).
8. 자동 업데이트가 작업 중 NVIDIA 드라이버를 바꿔 Godot가 안 뜨는 일을 겪고, 원인과 막는 법을 정리했다 (위 "설치" 아래).

**의미**
- **증상과 원인을 구분했다.** "멈춤"은 증상이었고, 그래서 멈춤 복구 (뒷걸음, 방향 틀기)는 늦은 대처였다. 원인 (발이 뜸 -> 몸이 돎)을
  고치니 멈춤 자체가 사라졌다. 어제 넣은 걸음 속도 상한도 증상 쪽 처방이었다 (넘어짐 0은 판정이 일렀던 탓).
- **짐작은 재서 확인했다.** "지도가 가려서 얕게 본다"는 그럴듯한 짐작이었지만 지도를 실제와 나란히 놓자 틀렸고, 진짜 원인
  (4 cm 칸과 잡음 무시 기준 1.5 cm가 겹쳐 3 cm 벽이 안 보임)이 드러났다. 지도를 칸으로 나누는 것 자체가 만드는 오차다.
- **로봇이 아는 값만 쓴다는 원칙을 지켰다.** 참값 (실제 위치, 실제 지형)은 원인을 찾을 때만 쓰고, 고친 알고리즘은 LiDAR 지도와
  주행거리만 쓴다. 실제 로봇에 그대로 옮길 수 있는 수정이다.
- **결과를 통계로 판단했다.** 같은 조건도 출발 시각에 따라 결과가 흔들려 48번으로는 ±4번이 우연이다. 120번 비교, 판정 기준을
  바꾸면 기준선도 다시 재기, 바뀐 실행 하나하나 대조로 "좋아 보이는 것"과 "좋아진 것"을 가렸다.
- **실패한 시도도 남겼다.** LiDAR 이동 재기, 발 더 내리기, 멈춤 복구가 왜 안 됐는지 적어 두면 같은 길을 다시 걷지 않는다.
  발 접촉 신호가 정상 걸음에서도 깜빡인다는 것은 앞으로 접촉을 쓰는 기능 (착지 감지, 미끄러짐 감지)에 미리 알아야 할 사실이다.
- **실시간 결과는 PC 상태를 함께 본다.** Chrome 탭 하나와 자동 업데이트만으로 늦은 제어 주기가 15번에서 625번이 되고 결과가 달라졌다.
  보행기 비교는 lockstep 시험대로 하고, 실시간 시나리오는 늦은 제어 주기 수와 함께 읽는다.

### 무른 흙에서 높이 추정이 계단처럼 올라갔다 (2026-12-09)

**계기**: `two_cars_cross`에서 로봇 발자국도 보려고 로봇 발 흙 (`foot_soil`, 차 바퀴와 같은 kphi 1.0e7)을 켰더니 시드 3개 모두
출발 직후 요철 구간 (x 1~3 m)에서 넘어졌다. 평지 15초로 나눠 보니 **지형 인지와 발 흙을 함께 켤 때만** 못 걸었다:

| 지형 인지 | 발 흙 | 15초 동안 간 거리 |
|---|---|---|
| 끔 | 없음 / 보통 흙 (firm) | 3.5 / 5.3 m |
| 켬 | 없음 / 보통 흙 (firm) | 3.1 / **0.67 m** |

**원인: 발이 빠지는 것을 몰라 높이 추정이 걸음마다 올라간다** (보통 흙, 평지)

| 시각 | 1 s | 3 s | 6 s | 14 s |
|---|---|---|---|---|
| 실제 몸통 높이 | 0.26 m | 0.23 m | 0.25 m | 0.23 m |
| 추정 높이 오차 | 0 | +0.14 m | +0.40 m | **+1.02 m** |

1. 추정기는 발이 닿는 순간의 접촉점 높이를 기억하고, 몸통 높이 = 그 높이 + 다리 길이로 정한다.
2. 무른 흙에서는 디딘 뒤 발이 2 cm쯤 더 빠지고 몸도 같이 내려가는데, 다리 길이는 그대로라 추정은 내려간 걸 모른다 (+2 cm).
3. 다음에 디딘 발은 이 틀린 몸통 높이로 기억된다. 그래서 관절로 재면 "새 발이 2 cm 높은 곳 (계단)에 디뎠다"가 되고 걸음마다 쌓인다.
4. LiDAR 지도도 이 높이로 쌓여 계단처럼 솟는다. 보행기는 오르막을 오르려다 거의 못 나아가고, 요철에서는 넘어졌다.
5. 지형 인지를 끄면 이 높이를 쓰지 않아 드러나지 않았다. 다리로만 위치를 추정하는 실제 로봇도 무른 땅에서 같은 처지다.

**해 본 것**

| 방법 | 결과 |
|---|---|
| 앞발이 디딜 때 지도의 절대 높이에 맞춤 | 효과 없음: 지도도 같은 틀린 높이로 쌓여 함께 틀어진다 (디딘 발 - 지도가 -5 mm로 작게 나옴). 앞발이 디디는 곳은 0.5초쯤 전에 본 곳이다 |
| 같은 방법 (절대 높이), 단단한 땅에서 | 오히려 추정이 위로 밀렸다: 접촉점이 지도보다 늘 10 mm 낮다 (흩어짐 2.3 mm). 맞출 때마다 1 cm 올라가고 그 뒤 지도도 올라가 반복 (10월에 뺀 보정과 같은 현상) |
| **새 발과 최근 디딘 다른 발 사이 높이 차를 관절 대신 지도의 두 자리 높이 차로** | 효과 있음 (아래). 두 자리는 비슷한 때 스캔해 지도 전체가 틀어져도 차는 맞고, 10 mm 치우침도 지워진다 |
| 그 차를 관절 값과 반씩 섞음 | 부족: 빠진 깊이의 절반이 걸음마다 남아 쌓였다. 지도 값만 쓴다 |
| 출발 발밑 채우기 없이 | 무른 흙에서는 로봇이 처음에 거의 못 나가 뒷발이 늘 지도가 빈 곳 (앞쪽 LiDAR가 못 본 출발 자리)을 디뎌 기준이 없었다 |
| 지도 칸 평평함 기준 2 cm | 평지는 됐지만 요철 (±1.5 cm, `two_cars_cross` 출발 구간)에서 거의 못 써서 표류가 다시 쌓였다 (16초 +1.1 m, 사용자가 Godot로 본 실행이 요철을 15초 버둥대다 넘어짐). 3.5 cm로 넓혔다 |
| 앞발끼리만 잇기 (뒷발은 앞발 구멍에 디뎌 지도와 안 맞으니) | 더 나빴다: 기준이 너무 적어 보정이 136 -> 30번 |

**고친 것**
- `control/estimator.py` `relink_new_contacts`: 발이 새로 디딜 때, 1초 안에 디딘 다른 발들의 (디딘 순간 자리, 높이)를 기준으로
  "기준 높이 + 지도(새 자리) - 지도(기준 자리)"로 접촉점 높이를 정한다. 지도 칸은 주변 3x3 높이 범위가 3.5 cm 안일 때만 쓴다 (`perception.height_fix_flat`. 요철은 통과, 자국 벽 같은 큰 꺾임은 뺀다).
  디딘 순간은 빠지기 전 흙 표면이라 기준으로도 맞다. 몸통 높이, 지면 높이를 함께 다시 계산한다.
- `control/terrain_map.py` `seed_under_robot`: 처음 한 번, 출발 때 서 있는 발밑을 네 발 접촉 높이 (+10 mm 치우침)로 지도에 채운다
  (출발은 평평한 땅이라고 본다. 지형 지도 프로그램들이 흔히 쓰는 방법).
- 지형 인지 트롯이면 켜진다. 끄기: `controller.perception.height_fix: false`.

**결과** (평지 15초, 지형 인지 켬)

| 흙 | 추정 높이 오차 (전 -> 후) | 간 거리 (전 -> 후) |
|---|---|---|
| 흙 계산 없음 (단단) | 약 0 -> -3 cm | 3.1 -> 3.0 m |
| 단단한 흙 (hard, 발 1.0 cm) | -> +14 cm | -> 3.5 m |
| 차와 같은 흙 (kphi 1.0e7, 발 1.4 cm) | +92 cm -> **+21 cm** | 4.0 -> 3.6 m |
| 보통 흙 (firm, 발 1.8 cm) | +1.2 m -> **+30 cm** | 0.67 -> **3.6 m** |
| 무른 흙 / 진흙 | +2.6 / +3.2 m -> +1.9 / +1.0 m | 거의 못 감 (아래) |

- 요철 + 평지 16초 (`two_cars_cross` 지형, 차 없이, lockstep): 흙 없음 3.4 -> 4.7 m, 차와 같은 흙 (1.0e7) 2.3 -> **4.7 m** (높이 오차 +1.1 -> +0.25 m).
- `two_cars_cross` + 로봇 발 흙 (1.0e7): 넘어짐 3 / 3 -> **다 건넘 3 / 3** (14.4 ~ 14.7 m. 평평함 기준 2 cm일 때는 2 / 3).
  `--set foot_soil.preset=firm --set foot_soil.soil.bekker_kphi=1.0e7`로 켠다 (Godot에서 로봇 발자국이 보인다).
- 자국 건너기 시험대 120번 (흙 없음): 117 -> **117** (평평함 기준 2 cm일 때 115). 결과 파일 `runs/probe_rut_crossing/height_fix_flat35.jsonl`.
- 남은 표류: 1.0e7 흙에서 초당 약 1.5 cm (뒷발이 앞발 구멍에 디디는데 지도에는 구멍이 없어 그만큼 높게 이어지는 것으로 짐작).
- 보통 흙 (firm, 발 1.8 cm)은 요철에서 높이 오차가 작아도 (+0.25 m) 16초에 1.2 m밖에 못 간다: 높이 추정이 아니라 보행의 문제다.
- **무른 흙과 진흙은 맨발로는 걷기 자체가 안 된다**: 지형 인지를 꺼도 15초에 0.27 m (무른 흙), 0.99 m (진흙).
  원인은 흙 속에서 발을 앞으로 옮기는 저항 (쟁기질)이었고, 설피로 풀었다 (아래 "무른 흙과 로봇 발" 절의 "설피").

### 보행기 개선 정리: 성공 요인 (2026-12-05 ~ 09)

| 항목 | 처음 | 지금 |
|---|---|---|
| 자국 건너기 시험대 120번 | 77 (64 %) | **117 (98 %)** |
| `two_cars_cross` (흙 없음) | 가끔 자국 앞에서 멈춤 | 5 / 5 건넘 |
| `two_cars_cross` + 로봇 발 흙 (1.0e7) | 0 / 3 (모두 넘어짐) | **3 / 3 건넘** |
| 보통 흙 평지, 높이 추정 오차 (15초) | +1.2 m | +0.3 m |

1. **증상 대신 원인을 쫓았다.** 자국에서 "멈춤"은 증상이었고, 멈춤 복구 (뒷걸음, 방향 틀기)와 걸음 속도 상한은 늦은 처방이었다.
   실패 실행과 성공 실행을 나란히 놓자 실패는 모두 "몸이 홱 도는 것"으로 시작한다는 차이가 보였고, 그것이 전환점이었다.
   무른 흙도 "넘어진다"가 아니라 "높이 추정이 계단처럼 올라간다"를 찾은 뒤에야 고칠 수 있었다.
2. **짐작은 재서 확인했다.**

   | 짐작 | 재 보니 |
   |---|---|
   | 벽에 가려 지도가 자국 바닥을 얕게 본다 | 지도는 정확했다. 벽에 걸친 칸 (중간 높이)이 평평하게 평가된 것 |
   | 지도 높이에 맞추면 된다 | 지도도 같이 틀어져 소용없었다. 절대 높이가 아니라 두 자리 높이 차를 써야 했다 |
   | 넘어진 건 차 감시가 세워서다 | 이미 요철에서 15초째 버둥대던 중이었다 |

3. **좁혀서 다시 만들었다.** 실시간 차 시나리오의 실패를 차 없는 lockstep 실행으로 옮겨, 같은 조건이면 같은 결과가 나오게 한 뒤
   하나씩 바꿨다. "지형 인지 켬/끔 x 흙 켬/끔" 표 하나로 두 기능의 조합에서만 생기는 문제임을 바로 알았다.
4. **결과는 통계로 판단했다.** 같은 조건도 출발 시각에 따라 크게 흔들려 120번씩 비교했다. 15번으로는 "고친 것 같다"
   (먼 후보 11 / 15)였던 것이 45번에서는 나빠진 것 (33 / 45, 기준 39)으로 드러났다. 바뀐 실행을 하나하나 대조해
   "좋아 보이는 것"과 "좋아진 것"을 가렸다.
5. **고칠 때마다 다른 곳을 다시 확인했다.** 높이 보정은 흙 없는 땅에도 영향을 주므로 매번 기존 120번 시험과 회귀 시험을 다시 돌렸다.
   평지에서만 시험해 놓친 요철 문제는 실제 시나리오를 Godot로 돌려 본 덕에 잡았다.
6. **로봇이 아는 값만 썼다.** 참값 (실제 위치, 실제 지형)은 원인을 찾을 때만 쓰고, 고친 알고리즘은 LiDAR 지도, 관절, 발 접촉만 쓴다.
   실제 로봇에 그대로 옮길 수 있는 수정이다.
7. **실패한 시도도 기록했다.** LiDAR 이동 재기, 발 더 내리기, 멈춤 복구, 먼 후보, 앞발끼리만 잇기가 왜 안 됐는지 남겼다.
   그 과정에서 쓸모 있는 사실도 얻었다: 정상 걸음에서도 발 접촉 신호 (20 N)가 자주 깜빡이고, 발 접촉점이 지도보다 늘 10 mm 낮다.

**다음**: 무른 흙 (soft, mud)에서 걷기 (발이 6~18 cm 빠지는데 7 cm만 든다), 5 cm·0.25 m/s·75° 자국 (87 %, 남겨 둔 아이디어: 걸음 주기 늘리기),
`test_rt_core.py`를 통째로 돌릴 때만 실패하는 시험 하나 (이번 작업 전부터).

### 멈춤 복구: 선택 기능, 기본 끔 (2026-12-05 ~ 06)

멈춘 것을 알아채면 살짝 뒷걸음쳤다가 방향을 조금 틀어 다시 가고, 넘어가면 원래 방향으로 돌아온다 (`control/stuck_recovery.py`).
켜기: 시나리오 `controller.perception.stuck_recovery: {}` (세부 값은 그 안에). 시험대에서 효과가 없어 기본으로 켜지 않는다 (아래 결과).
1. **알아채기**: 앞으로 가라는데 2초 동안 앞 방향으로 **명령대로 갔을 거리의 절반**도 못 나가면 버둥댄다고 본다 (로봇이 아는 주행거리 위치만 쓴다).
   앞 방향 성분만 본다 (버둥대면 옆뒤로 흔들려 "움직였다"고 보인다). 처음에는 "5 cm도 못 나감"이었는데 아래처럼 거의 켜지지 않았다.
2. **살짝 뒷걸음**: 0.15 m/s로 0.7초 (약 10 cm). 걸린 발이 벽에서 떨어지고 걸음 위상이 바뀐다.
3. **방향 틀어 다시**: 목표 방위를 15° 틀어 간다 (시도마다 왼쪽, 오른쪽 번갈아). 네 발이 벽에 닿는 순간이 어긋난다.
4. **극복하면 원래 방향으로**: 멈춘 자리보다 40 cm 더 나가면 치우침을 없앤다 (방위 유지가 천천히 돌린다).
5. 3번 해도 안 되면 포기하고 명령이 바뀔 때까지 제자리걸음. 차 감시로 서 있을 때처럼 명령이 0이면 꺼진다.
MOP: `stuck_count`, `stuck_cleared`, `stuck_gave_up`, `stuck_events` (시각, 종류, odom x, y).

**첫 판 결과** ("5 cm도 못 나감", 15초 판정, 120번씩): 복구 끔 107 / 120, 켬 107 / 120. 실행 하나하나까지 같았고, **복구는 120번 중 1번만 켜졌다**.

**왜 알아채지 못하나: 미끄러지면 다리 주행거리가 "나아간다"고 착각한다**
3 cm 자국, 0.35 m/s, 90°, 출발 1.0초 (x 2.4 m 부근에서 막힘):

| 시각 | 실제 x | 로봇이 추정한 위치 x |
|---|---|---|
| 10.5 s | 2.37 m | 2.66 m |
| 15.0 s | 2.51 m | 3.21 m |

로봇은 디딘 발이 미끄러지지 않는다고 보고 다리 움직임으로 몸 속도를 계산한다. 자국 안에서 발이 헛디뎌 미끄러지면 실제로는
거의 제자리 (0.14 m)인데 추정은 0.55 m 나아간다. 그래서 주행거리만으로는 멈춤을 알 수 없다. 실제 로봇도 같은 처지다.

**알아채기를 "명령의 절반"으로 바꾼 까닭**: 미끄러져 추정이 부풀어도 명령만큼은 못 따라간다. 2초 동안 앞으로 간 거리 / 명령대로
갔을 거리의 최솟값이 건넌 실행 14번 중 13번은 0.78 이상, 실패 13번 중 12번은 0.37 이하였다 (나머지 실패 1번은 버둥대지 않고 갑자기 넘어짐).
LiDAR로 실제 이동을 재는 방법도 해 봤으나 믿을 만하지 않았다 (위 "함께 해 본 것").

**두 번째 판 결과** (벽 칸 수정 뒤, 15초 판정, 120번): 복구 끔 117, **켬 116**. 복구는 4번의 실행에서 5번 켜졌다.
넘어질 것을 멈춤으로 바꾼 것 1번, 건넜을 것을 넘어짐으로 바꾼 것 1번, 나머지는 결과 같음.
실패는 몸이 홱 돌면서 바로 넘어지는 경우라, 알아챘을 때는 이미 늦다. 그래서 기본은 끄고 선택 기능으로 남긴다.
결과 파일: `runs/probe_rut_crossing/edge_range_rec.jsonl`.

### RViz에서 보기 (`--rviz`)

- **Algorithm terrain map** (`/control/terrain_map`): 알고리즘이 LiDAR로 만든 **elevation map**. 디딜 곳은 이 지도로만 계산한다.
  - **타일 하나** = 지도의 4 cm × 4 cm 칸. LiDAR 점이 떨어진 칸만 그려지고, 아직 못 본 칸은 비어 있다.
  - **타일 높이** = 그 칸에 저장된 지면 높이 (점들의 평균).
  - **타일 색** = 절대 높이가 아니라 **몸통 기준 지면(네 발 지면 높이 평균)과의 차이**. 같으면 회색, 낮을수록 파랑, 높을수록 빨강
    (±8 cm에서 가장 진함). 그래서 바퀴 자국 바닥은 파랗게 보인다.
- **Footholds** (`/control/footholds`):
  - **주황 공**: 공중에 있는 발이 고른 착지 자리.
  - **하늘색 공**: 디딘 발의 자리.
  - **회색 공**: 지형을 몰랐다면 디뎠을 자리 (원래 디딜 위치).
  - **흰 선**: 회색 공에서 고른 자리까지. 벽을 피해 얼마나 옮겼는지를 보여 준다.
- 디딜 곳 후보를 평가할 때 쓰는 값이 바로 타일들의 높이다. 후보 칸과 1~2칸 옆 칸들의 높이 차로 모서리를 판단하고,
  고른 칸의 높이로 발을 얼마나 내릴지 정한다. 공이 파란 줄(자국) 경계를 피해 바닥 가운데나 자국 밖 평지에 놓이는 것이 그 결과다.
- **지면이 두 개 보인다**: **Terrain**은 시뮬레이터의 실제 지형(렌더 스트림으로 받은 참값, 알고리즘은 모름)이고,
  **Algorithm terrain map**은 알고리즘의 elevation map이다. 둘이 어긋나 보이면 그만큼이 위치 추정 표류다.
  알고리즘 표시는 알고리즘 좌표계 `odom`에 있다. 러너가 `world -> odom`을 시작 위치로 맞춘 뒤, **계속 로봇에 맞춰 다시 정렬한다**
  (실제 몸통 위치 - 추정 위치를 1초 저역통과, 평행이동만, 10 Hz, 표시 전용). 그래서 로봇 주변 지도는 실제 지면에 붙어 보이고,
  오래전에 쌓은 먼 칸에만 그동안의 추정 표류가 남아 보인다. 한 번만 맞추던 때는 오래 걸으면 지도 전체가 떠오르거나 옆으로 밀렸다.
- **갱신 속도**: 화면의 지도는 0.5초마다, 디딜 곳은 0.1초마다 갱신한다. 알고리즘 안의 지도는 스캔마다(0.1초) 바뀌므로 화면 지도가 조금 늦게 보일 수 있다.
- 같은 프로세스 실행은 러너가, `--controller-node`는 알고리즘 노드가 발행한다 (명령을 보낸 뒤 발행하므로 명령 지연에 영향 없음).

**MOP 추가**: `edge_touchdowns` = 착지 중 참 지형 모서리(발 주변 ±4 cm 높이 차 > 2 cm)에 디딘 횟수 (판정자 쪽 참값으로 계산).

**결과** (시드별 센서 잡음을 바꿔 여러 번. 한 번 실행은 성공/실패가 우연히 갈려 판단에 쓰지 않았다)

| 시나리오 (시드 수) | 지형 모름 | 지형 인지 |
|---|---|---|
| vehicle_crossing (5) | **3번 넘어짐**, 2번 자국에 걸림 (전진 1.9~2.3 m), 모서리 착지 8~21 | **0번**, 4번 두 자국 통과 (약 5.05 m, 모서리 착지 0~2), 1번 첫 자국에 걸림 (2.31 m) |
| rut_crossing, Chrono 없이 만든 상자형 자국 5 cm (5) | 0번 넘어짐, 모두 첫 자국에서 막힘 (1.9~2.1 m) | **0번**, 4번 통과 (4.86~5.09 m), 1번 두 번째 자국 앞 (3.34 m) |
| vehicle_crossing_soft, 자국 15 cm (3) | 3번 넘어짐 | 3번 넘어짐 |
| hmmwv_follow, 자국 안을 따라 걷기 (5) | 2번 넘어짐 | 3번 넘어짐 |
| flat_trot (3) | 전진 3.88~3.94, CoT 2.40~2.44 | 3.88~3.90, CoT 2.49~2.50 (차이 없음) |
| rough_rut (3) | 전진 4.01~4.09, CoT 3.56~3.98 | 3.91~4.41, CoT 3.31~4.28 (차이 없음) |
| footprints (3) | 전진 4.78~4.81 | 4.72~4.75 (차이 없음) |

2026-10-08 보행기 수정(속도 보정 와인드업 방지, 다리 처짐 시 일어서기) 뒤 다시 잰 값이다. 이전 값과 비교하면 지형 모름 트롯은 넘어짐이 줄었다
(vehicle_crossing 4 -> 3번, rut_crossing 2 -> 0번, hmmwv_follow 4 -> 2번: 자국에 걸려 있는 동안 적분이 쌓였다가 한꺼번에 밀어붙이던 것이 없어져
넘어지는 대신 걸린 채 멈춘다). 지형 인지는 대부분 같고, vehicle_crossing 시드 3이 첫 자국에 걸렸으며(이전 5개 모두 통과), 15 cm 자국 넘어짐이 2 -> 3번이다.
시드 3이 약한 것은 10-07 추정기 높이 수정 때 rut_crossing에서도 보였다. 시드 3~5개라 1번 차이는 우연일 수 있다.

조정하며 확인한 것 (모두 여러 시드로 비교):
- **1.5 cm 이하 높이 차는 모서리로 보지 않는다**: 없으면 거리 잡음(1 cm)과 발자국에 반응해 vehicle_crossing에서도 5번 중 4번 넘어졌다.
- **턱 넘기는 두 끝보다 2 cm 넘게 높을 때만**: 없으면 요철 지도 잡음 때문에 매번 발을 더 들어 rough_rut CoT가 15~40% 늘었다.
- **옆 옮김(±4 cm)은 기본 끔** (`perception.foothold.max_side=0.04`로 켬): 나란한 자국(hmmwv_follow)에서는 조금 나았지만(끝까지 간 시드 0 -> 2개),
  가로 자국(vehicle_crossing)에서 5번 중 1~2번 넘어졌다. 지도의 자국 벽 칸이 들쭉날쭉해 다리를 쓸데없이 옆으로 흔드는 것으로 보인다.
- **디딘 발 아래 지도 높이로 몸통 높이 고정**: 시험했으나 발이 지면에 몇 mm 파고드는 만큼이 스캔마다 누적되어 표류가 오히려 늘었다 -> 뺐다.
- **발마다 높이 맞추기를 작은 높이 차에서 줄이기**: 몸통 기준 높이와 어긋나 vehicle_crossing 넘어짐이 늘었다 -> 기본 끔.

**한계**: 자국 안을 따라 걷기(hmmwv_follow)와 15 cm 자국은 아직 자주 넘어진다. 트롯은 걸음 주기가 고정이고 옆 방향 위치 제어가 없어
자국 벽 쪽으로 흘러가는 것을 막지 못한다. 이 경우는 걸음 조절(멈춤, 짧은 걸음)이나 학습 정책이 필요할 것으로 보인다.
LiDAR를 켜면 같은 프로세스 실행이 약 5배 느려진다 (스캔 계산).

### 지형 인지 정책의 관측 규약 (`observation_perceptive`, 명세 0.5.0)

학습 정책(모방이든 강화학습이든)이 지형을 입력으로 받을 때의 규약이다. `specs/go2_control.yaml`에 있다.
- 256차원 = 기존 47개(`observation`과 같은 순서, 같은 값) + `height_scan` 209개.
- `height_scan`: 몸통 기준 격자(앞뒤 -0.30~+0.60 m × 옆 ±0.25 m, 5 cm 간격, x 바깥 반복·y 안쪽 반복, 오름차순)를
  몸통 방향(yaw)으로 돌린 점들의 지면 높이 - 몸통 높이 + 0.26 m. ±0.30 m에서 자르고 5배. 모르는 칸은 0.
  평지에 서 있으면 모두 약 0이다 (0.26 m는 트롯이 평지에서 실제로 서는 몸통 높이).
- **학습할 때**(시뮬레이터)는 참 지형에서, **배치할 때**(알고리즘 노드)는 LiDAR 높이 지도에서 같은 격자를 뽑는다.
  두 값이 같은 뜻인지 `test_height_scan_input_matches_true_terrain`이 확인한다 (걷는 동안 오차 폭 4 cm 이내, 격자점 70% 이상 앎).
- 배치: 정책 카드의 `observation`에 `height_scan`이 있으면 알고리즘 노드가 카드의 `perception: {sensor: front_lidar}`로 지도를 만든다.
  코드 수정 없이 카드만으로 된다. 같은 프로세스와 ROS 노드 실행 결과가 같다 (rut_crossing 전진 1.74 / 1.74 m, 지연 20 ms).

**시나리오 `rut_crossing`**: vehicle_crossing의 바퀴 자국(평평한 바닥, 가파른 벽)을 Chrono 없이 MuJoCo 지형 패치(`rut`, `profile: box`)로
재현했다. 빠르게 돌릴 수 있어 학습과 반복 시험에 쓴다. 지형을 모르는 트롯은 첫 자국에서 막히고 지형 인지 트롯은 통과한다.

## Godot 4 렌더러 (`--godot`, 2026-10-18)

RViz, MuJoCo 화면과 같은 중립 렌더 스트림을 받는 세 번째 렌더러다. 시뮬레이터는 바꾸지 않았다.

```bash
python -m sim.runner scenarios/flat_trot.yaml --godot                       # Python
python -m sim.rt_link scenarios/soil_strip.yaml --brain shm --godot         # C++ 코어 (실시간)
python -m sim.runner scenarios/vehicle_crossing.yaml --godot                # HMMWV (Chrono)
python -m sim.runner scenarios/vehicle_crossing.yaml --map-server --godot   # 지형을 맵 서버에서 (3b)
python -m sim.runner scenarios/vehicle_crossing.yaml --map-server --ros2 --realtime   # 렌더러를 나중에 붙일 시뮬레이터 (--ros2: 바디·상태 스트림)
python -m viz.godot_launch                                                  # 다른 터미널에서 나중에 붙이기 (맵 서버가 있으면 거기서: 늦게 열어도 이미 생긴 자국이 보인다)
python -m sim.rt_link scenarios/rut_crossing.yaml --brain shm --godot-lidar  # + LiDAR 점군
python conformance/test_render_stream.py                                    # 중계기 메시지 시험 포함
```

**Godot을 띄우는 방법** (2026-10-26). 같은 시뮬레이션을 보되, 렌더러를 누가 언제 띄우고 지형을 어디서 받느냐가 다르다.

| | 1. `--godot` | 2. `--map-server --godot` | 3. `--map-server --ros2` + `viz.godot_launch` |
|---|---|---|---|
| 터미널 | 하나 | 하나 | 둘 (시뮬레이터, 렌더러) |
| Godot 띄우는 쪽 | 시뮬레이터 (시작할 때) | 시뮬레이터 (시작할 때) | 사용자 (실행 중 아무 때나) |
| 지형 출처 | 시뮬레이터 스트림 (`/sim/terrain_patch`) | 맵 서버 | 맵 서버 (있으면 스스로 고름) |
| 늦게 붙기 | 해당 없음 (처음부터 같이) | 해당 없음 | 됨: 그 전에 생긴 자국까지 보인다 |
| 창을 닫으면 | 시험도 끝남 | 시험도 끝남 | 시험은 계속됨 (다시 열어도 됨) |
| 쓰는 때 | 그냥 보기 (가장 간단) | 맵 서버 시험을 보면서 | 렌더러를 나중에 붙이거나 3b 확인 |

```bash
python -m sim.runner scenarios/vehicle_crossing_lidar.yaml --godot                          # 1. 로봇이 자국을 넘는 모습 보기
python -m sim.runner scenarios/vehicle_crossing_lidar.yaml --map-server --godot             # 2
python -m sim.runner scenarios/vehicle_crossing_lidar.yaml --map-server --ros2 --realtime   # 3. 터미널 1
python -m viz.godot_launch                                                                  # 3. 터미널 2 (같은 ROS_DOMAIN_ID)
```
- 3에서 시뮬레이터에 `--godot`을 같이 주면 렌더러와 같은 포트(4243)를 써서 부딪힌다. `--ros2`만 준다 (바디·위치·상태·장면 매니페스트는
  이 스트림에서 온다. 없으면 Godot 정보판에 `WAITING FOR SIMULATOR`).
- `viz.godot_launch`는 맵 서버를 띄우지 않는다. 떠 있는 맵 서버가 있으면 거기서 받고, 없으면 시뮬레이터 스트림에서 받는다 (`--terrain
  map|stream`으로 정할 수 있다). 어느 쪽으로 정했는지는 `build/godot_view/godot_bridge.log`의 `지형:` 줄.
- 늦게 붙으면 시뮬레이터 스트림은 최근 패치 500개만 다시 준다: 실행이 길면 앞부분을 놓친다. 맵 서버는 스냅샷으로 지금 지형 전체를 준다
  (`conformance/test_map_render.py`: 변경 700개 뒤에 붙으면 스트림은 약 18000칸이 틀리고 맵 서버는 같다).

```
[시뮬레이터] ── ROS2 중립 스트림 ──▶ viz/godot_bridge.py ── TCP 127.0.0.1:4243 (한 줄에 JSON) ──▶ godot/ (Godot 4 프로젝트)
 (그대로)      매니페스트, 지형 패치,    (중계기, mj_ros)                                      GDScript main.gd: 메시, 지형,
               화면 발자국, TF, 상태                                                         발자국, 흙 지역, 정보판, 카메라
```
- **설치**: Godot 4.7.2 공식 바이너리를 `~/Applications/godot`에 둔다 (공식 SHA512 확인). 다른 위치면 `GODOT_BIN`.
  `--godot`이 중계기와 Godot를 함께 띄우고, 창을 닫으면 끝난다 (RViz와 같다).
- **왜 중계기**: GDScript는 ROS2를 직접 받지 못한다. 중계기가 받아 Godot가 바로 쓸 형태로 TCP로 넘긴다 (Godot 기본 TCP만 써서 추가 패키지 없음).
  지형 창(로봇 주변 6 m, 2 m 벗어나면 옮김), 화면 발자국(지형 - 깊이), 흙 지역 색, 높이 명암은 RViz 어댑터와 같은 규칙으로 중계기에서 계산하고,
  Godot는 받은 격자로 메시만 만든다 (약 4 Hz, 바뀌었을 때만). 포즈는 약 30 Hz.
  **Godot는 렌더러만** (2026-11-29 정리): 물리 계산을 하지 않는다 (Godot 자체 물리 엔진도 쓰지 않는다. `_physics_process` 없음).
  로봇 동역학은 MuJoCo (러너), 차와 흙은 Chrono (차 프로세스), 드론은 러너의 경로 계산, 지형 원본은 Terrain Map Service와 맵 서버, LiDAR 광선은 센서 렌더러 (러너)가 계산한다.
  Godot는 받은 모양 파일로 메쉬를 만들어 받은 위치에 놓고, 받은 높이로 지형을 만들고, 카메라와 화면 문구만 처리한다. 중계기는 보여 주기 위한 계산 (지형 색, 명암, LOD)만 한다.
  그래서 렌더러를 켜든 끄든 바꾸든 시험 결과는 같고 (`test_render_stream`이 렌더러 코드가 `sim/`을 쓰지 않는지 확인), 다른 엔진 (Unreal 등)으로 바꿔 끼울 수 있다.
  나중에 카메라 영상 센서가 필요하면 Godot가 받은 장면을 그려 로봇 카메라 영상을 만드는 "센서 렌더러" 역할도 할 수 있다 (그때도 물리는 하지 않는다).
  **몇 Hz로 도나**: 고정 주기가 없다. 화면 한 장 (프레임)마다 한 번 `_process`에서 TCP로 와 있는 메시지를 모두 읽어 적용하고 카메라를 갱신해 그린다.
  프로젝트에 프레임 상한이 없고 수직 동기가 켜져 있어 최대는 모니터 주사율 (보통 60 Hz)이다. 이 PC는 GPU 드라이버가 안 올라와 OpenGL을 소프트웨어 (llvmpipe)로 그려 실제는 더 낮을 수 있다 (재지 않았다).
  지형 메시지가 오면 GDScript가 꼭짓점 수만 개로 메쉬를 다시 만들어 그 프레임이 잠깐 끊길 수 있다. 입력이 오는 빈도 (중계기 상한): 바디 위치 30 Hz, 정보판 10 Hz,
  가까운 땅 최대 4 Hz, 먼 땅 최대 1 Hz, 점군·디딜 곳 10 Hz. 위치 사이 보간이 없어 화면이 60 Hz여도 움직임은 30 Hz다 (3 m/s 차는 한 번에 약 10 cm).
  남은 것: 화면에 실제 프레임 수 표시 (약 10분), 위치 보간 (약 30분).
  **Unreal도 같은 자리에 들어간다**: `docs/ue5_integration.md` (2026-10-06, 보류)에 같은 원칙 (물리는 MuJoCo·Chrono, UE는 받은 위치로 그리기와 센서만, 액터는 키네마틱)으로
  계획이 있다. 중립 렌더 스트림과 좌표 변환식 (`sim/adapters.py`, y 반전, m → cm)은 이미 있고, 차·드론·넓은 지형·LOD도 같은 스트림에 실려 있다.
  UE 쪽 어댑터 (C++: UDP 수신과 시각 보간, 장면 목록 로더, 런타임 지형 메쉬)와 ROS2 없는 UDP 송신 (`--render-udp`, Godot 중계기의 TCP 방식을 고치면 된다)이 남았다.
  UE를 쓰면 사실적인 카메라 영상이나 UE 안의 LiDAR로 센서 데이터를 만들 수 있다 (충돌 형상은 켜 둔다). 이 PC는 GPU 드라이버와 메모리 때문에 어려워 **PC 업그레이드 뒤에 시도한다** (2026-11-29 정함).
  **먼 땅** (2026-11-22, 거리별 LOD): 세계 지도가 가까운 창보다 크면, 세계 지도 전체를 굵은 칸 (4만 칸 이하, 예: 25 cm)으로 1 Hz까지 따로 보내
  가까운 땅 바깥을 채운다 (`layer: far`). 칸 묶음은 창 이동 단위 (1 m = 20칸)를 나누어떨어지게 골라 먼 땅 꼭짓점이 가까운 창 경계에 정확히 놓이고,
  창 안의 칸은 구멍 (`hole`: 먼 땅 꼭짓점 행, 열 범위)으로 알려 Godot가 삼각형을 만들지 않는다 (먼 땅이 자국을 덮거나 경계에 틈이 생기지 않게. `test_godot_bridge_far_terrain`).
  처음에는 창 안쪽 꼭짓점을 1 m 내려 숨겼는데, Godot가 꼭짓점 법선 (밝기)을 옆 꼭짓점 높이로 계산해 경계 꼭짓점이 그 1 m를 보고 기울어,
  가까운 땅 바로 바깥에 밝기가 다른 25 cm 띠가 생겨 경계가 티 났다. 높이를 그대로 두고 삼각형만 빼서 고쳤다.
  **먼 땅의 자국이 끊겨 보였다** (2026-11-28, `two_cars_cross`): 지도를 x ±20, y ±38 m로 넓히자 칸 수 상한 (4만)에 걸려 먼 땅이 50 cm 칸이 됐고,
  50 cm마다 한 점의 높이만 뽑아 폭 25 cm 자국이 뽑은 점에 걸리는 곳만 보였다. car_a가 몇 cm 옆으로 비키자 y 약 4 m부터 자국이 사라졌다
  (저장한 지도에는 끊김이 없었다. 중계기가 보낼 먼 땅을 그림으로 그려 확인했다).
  고친 것: 먼 땅 꼭짓점 높이를 둘레 k x k 칸의 평균으로 (numpy 누적합, `box_mean`). 자국이 두 묶음에 걸쳐도 반씩 남아 이어진다.
  최소값은 요철을 실제보다 낮게 그려 가까운 땅 경계에 단차가 생겨 쓰지 않았다. 가까운 땅과 맞닿는 경계 꼭짓점만 점 높이 그대로다.
  상한을 6만 칸으로 올려 이 지도도 25 cm 칸이다 (4만 9천 칸, 만드는 데 약 20 ms). 먼 땅의 자국은 평균이라 실제 (약 3 cm)보다 얕게 (약 2 cm) 조금 넓게 보인다.
  같이 고친 것: 중계기가 맵 서버 변경이 올 때마다 지도 전체 (약 120만 칸)를 다시 합성했다 (차 두 대면 1초에 약 10번). 지형을 보내는 빈도 (초당 4번)까지만 합성한다.
- **좌표**: 스트림은 ROS(REP-103: x 앞, y 왼쪽, z 위). Godot 장면 맨 위 노드 하나를 X축 -90° 돌려(ROS (x, y, z) -> Godot (x, z, -y))
  그 아래에서는 ROS 좌표를 그대로 쓴다. 두 좌표계 모두 오른손 좌표계라 회전만 하면 되고, 변환하는 곳이 이 한 군데다.
  OBJ는 Godot가 직접 읽는다 (같은 PC). 법선은 원래 감김(바깥이 반시계)으로 구하고, 삼각형 순서는 Godot 앞면(시계)으로 뒤집는다.
- **그리는 것**: 로봇·HMMWV 메시, 지형(패치·지형 창·화면 발자국), 흙 지역 색과 이름, 발 접촉 구, 경로, 명령 화살표, 정보판(끝나면 최종 MOP),
  몸통을 따라가는 카메라.
- **카메라 조작** (바라보는 점 둘레를 도는 궤도 카메라. 화면 아래에 안내 문구):
  왼쪽 끌기 = 돌리기, 휠 = 줌 인/아웃(0.5~60 m), 오른쪽·가운데 끌기 = 옮기기, F = 몸통 따라가기 켜기/끄기, R = 처음 시점.
  끄는 중인지는 마우스가 움직일 때 눌린 버튼으로 판단한다 (창 밖에서 버튼을 떼도 계속 돌아가지 않는다).
  처음 시점은 `GODOT_ARGS="--cam=방위,내려다보는각,거리"`(도, 도, m)로 바꿀 수 있다. 기본은 `-45,22.7,3.37`(왼쪽 뒤 위).
- **점군** (`--godot-lidar`, 선택): `--godot`에 더해 LiDAR 점군(`/sensors/<이름>/points`, 높이 색: 낮음 파랑 -> 높음 빨강)과
  알고리즘 지형 지도(`/control/terrain_map`, 지도 자기 색, 큰 점)를 그린다. 센서가 없으면 `front_lidar`를 켠다. L = 점군 보이기/숨기기.
  중계기(`--points`)가 점군 토픽을 찾아 구독하고, 센서 좌표계 -> 월드 변환(/tf)을 해서 약 10 Hz로 넘긴다.
  지형 지도는 알고리즘이 같은 프로세스일 때만 나온다 (`sim.runner`, `sim.rt_link --brain inproc`. RViz와 같다).
  `sim.runner`는 LiDAR를 같은 프로세스에서 계산해 실시간보다 느리다 (아래 "rut_crossing + LiDAR" 표). 실시간으로 보려면 `sim.rt_link --brain shm`.
  확인: rough_rut + 지형 인지(`sim.runner`, 점군과 지도), rut_crossing(`sim.rt_link --brain shm`, 점군, 늦은 스텝 0).
  `test_godot_bridge_points`: 센서 좌표 -> 월드 변환, 높이 색, TF 전에는 보내지 않음.
- **디딜 곳** (2026-10-24, 지형 인지 보행기일 때 저절로): 두뇌의 `/control/footholds`(RViz와 같은 MarkerArray)를 중계기가 찾아 구독하고
  odom -> 월드로 옮겨 약 10 Hz로 넘긴다. 다리마다 고른 곳(공중 다리 주황 큰 구, 디딘 다리 하늘색), 원래 자리(회색 작은 구), 옮긴 만큼의 흰 선분.
  선분은 다리에 가려도 보이게 그린다. L로 점군과 함께 끄고 켠다. 지형 지도처럼 알고리즘이 같은 프로세스이거나(`sim.runner`,
  `sim.rt_link --brain inproc`) 다른 프로세스 두뇌가 발행할 때(`--brain ros`, 렌더러가 켜져 있으면 저절로) 나온다. `--brain shm`에서는 안 나온다.
  확인: rut_crossing + 지형 인지(`sim.runner`, `sim.rt_link --brain inproc`, `--brain ros`)에서 구와 선분이 다리 아래에 나왔다
  (ros 실시간: 넘어짐 없음, 늦은 명령 3, 디딜 곳 메시지 67개). 디딘 다리의 구는 발 접촉 표시(초록 구)와 거의 같은 자리라 겹쳐 보인다.
  `test_godot_bridge_footholds`: odom -> 월드, 구 크기·선분 끝점, TF 전에는 보내지 않음.
  (`sim.rt_link --brain inproc` 실시간 지형 인지는 늦은 명령 45개에 넘어졌다. 실시간 지형 인지는 shm/ros 두뇌를 쓴다)
  **`--brain shm`에서 안 나오는 이유**: 지형 지도와 디딜 곳은 두뇌 안에만 있는 상태다. inproc은 `rt_link`가 같은 프로세스의 두뇌 상태
  (`perception_snapshot()`)를 읽어 발행하고, ros 두뇌(`control/ros_node.py`)는 ROS2 노드라 직접 발행한다. shm 두뇌(`control/rt_brain.py`)는
  ROS2 없이 공유 메모리만 쓰고, 공유 메모리 규약에는 로봇 상태·관절 명령·이동 명령·LiDAR 스캔 칸만 있어 내보낼 길이 없다
  (같은 PC 최소 지연용으로 연결을 최소로 뒀다). 필요하면: (1) shm 두뇌가 렌더러가 켜졌을 때만 ROS2로 직접 발행 (단순, 실시간 두뇌에 ROS2가 들어감),
  (2) 공유 메모리에 지형 인지 칸을 더해 `rt_link`가 발행 (규약 v14, C++ 배치도 맞춤). 아직 하지 않았다. 지금은 화면이 필요하면 inproc이나 ros 두뇌를 쓴다.
  ```bash
  python -m sim.runner scenarios/rut_crossing.yaml --godot --set controller.perception.sensor=front_lidar                      # Python
  python -m sim.rt_link scenarios/rut_crossing.yaml --brain ros --godot --set controller.perception.sensor=front_lidar          # 실시간
  python -m sim.rt_link scenarios/rut_crossing.yaml --brain ros --godot-lidar --set controller.perception.sensor=front_lidar    # + 점군·지형 지도
  python -m sim.rt_link scenarios/rut_crossing.yaml --brain shm --godot --set controller.perception.sensor=front_lidar          # 비교: 안 나옴
  ```
  휠로 줌 인하고 낮은 각도로 돌려 보면 잘 보인다. 바퀴 자국 가장자리 근처에서 흰 선이 길어진다 (가장자리를 피해 옮김).
  안 나오면 실행 폴더 `godot_bridge.log`에 `디딜 곳 구독: /control/footholds`가 있는지 본다.
- **렌더러**: 호환 렌더러(OpenGL 3.3). 일반 커널에서는 GTX 1650으로 돈다. RT 커널에서는 NVIDIA 드라이버가 없어 소프트웨어 렌더링이 되며,
  느릴 것으로 보지만 아직 확인하지 않았다.
- **확인** (일반 커널, 시험용 스크린샷 `GODOT_ARGS="--shot=경로 --shot-frames=N"`: N프레임 뒤 PNG로 저장하고 끝냄):
  flat_trot(`sim.runner`, `sim.rt_link`), soil_strip(진흙 띠 색과 이름, 발자국 두 줄, 정보판 `soil mud_strip`),
  vehicle_crossing(HMMWV 메시, 바퀴 자국, 차와 거리). 메시 방향·면·조명이 맞게 나왔다.
  `test_godot_bridge_messages`: 지형 메시지의 높이 = 스트림 지형 - 발자국 깊이, 진흙 띠 색이 짙음, 정보판 문구.
  `test_viz_does_not_depend_on_physics`: 중계기는 MuJoCo도 sim도 불러오지 않는다.
- **화면 글자는 영어와 숫자만**: Godot 기본 글꼴에 한글이 없어, 정보판이나 이름표에 한글을 쓰면 바뀔 때마다 시스템 대체 글꼴을 찾느라
  화면이 거의 멈춘다 (2026-10-24 확인: 같은 상태 메시지가 영어면 정상, 한글이면 150프레임을 20초 안에 못 그림). 한글이 필요하면
  한글 글꼴을 프로젝트에 넣어 기본 글꼴로 지정해야 한다 (하지 않음).
- **로봇이 아닌 출처도 그린다**: 상태에 `info_lines`가 있으면 그 문구를 정보판에 쓰고, `command`가 없으면 경로와 명령 화살표를 생략한다.
  `base` 바디가 없으면 카메라는 장면의 첫 바디를 따라간다. 예: `conformance/replay_scm_probe.py` (SCM 시험 기록 재생:
  Chrono 기록 -> 중립 스트림 -> Godot. `--probe press`: 누르기, 자리 번호 1~4 (뜻은 `docs/img/scm_injection.png` 범례).
  `--probe rolling`: 굴리기, 줄 A / B / C (뜻은 `docs/img/scm_rolling.png` 범례). 구 표면의 빨강·검정 표시점으로 회전이 보인다).
- **아직 없는 것**: 같은 PC 밖의 Godot (중계기는 127.0.0.1만).

## 촬영 드론 (`drone`, 2026-11-28)

```bash
python -m sim.runner scenarios/two_cars_cross.yaml --godot     # Godot에서 V: 드론 시점
```

- **무엇**: 로봇 뒤 위쪽을 따라다니며 로봇을 바라보는 드론 (`sim/drone.py`). 시험 대상은 로봇이고 드론은 보여 주는 역할이다.
  시나리오에 `drone:`을 쓰면 켜진다 (지금은 `two_cars_cross`).
  ```
  drone:
    offset: [-2.5, 0.0, 2.0]   # 목표 지점: 로봇 몸통 기준 (앞 x, 왼쪽 y, 위 z, m). 로봇 방향으로 돌린다
    max_speed: 3.0             # m/s
    max_accel: 2.0             # m/s^2
    gain: 1.5                  # 목표까지 거리 -> 원하는 속도 (1/s)
    start: [-3.0, 0.0, 1.5]    # 처음 위치 (빼면 처음 목표 지점)
  ```
- **움직임 (경로 계산형, 물리 없음)**: 원하는 속도 = gain × (목표 − 위치)를 max_speed로 자르고, 속도는 max_accel까지만 바꾼다. 몸체는 가속 방향으로 기운다
  (쿼드로터가 수평 가속을 내려면 그만큼 기울어야 한다: 기울기 = atan(a / g), max_accel 2 m/s²면 최대 11.5°). 머리는 로봇 쪽을 본다. 로봇 몸통 참값과 제어 주기만 써서 결정적이다.
  프로펠러 추력, 자세 제어, 바람은 없다. 위치를 만드는 부분 (`FollowDrone.update`)만 바꾸면 나중에 쿼드로터 물리로 갈아 끼울 수 있다 (정함: 물리는 나중에, CPU가 모자라면 `--no-vehicles`로 차를 뺀다).
- **렌더 스트림**: 같은 프로세스 Chrono, 별도 프로세스 차와 같은 모양으로 장면 목록과 TF에 나간다 (바디 `drone_body`, physics_source `kinematic`, entity `drone`).
  출처가 여럿이면 `RenderSources`가 묶는다 (`Simulation.render_source`). 모양 (몸체, 팔 2개, 프로펠러 4개, 앞 프로펠러는 주황)은 `build/scene_meshes/drone/*.obj`로 만든다.
  센서 장면에도 들어가 로봇 LiDAR에 보일 수 있다 (뒤 위쪽이라 앞쪽 180° LiDAR에는 거의 안 보인다).
- **로봇 위치는 참값을 직접 읽는다 (메시지 없음)**: 드론은 러너 안에서 제어 주기마다 MuJoCo 물리 상태 (`d.qpos`, 로봇 몸통 위치와 방향)를 바로 받는다.
  토픽이나 메시지를 거치지 않아 늦음과 오차가 없다. 실제 드론이라면 카메라로 로봇을 찾거나 로봇이 보내는 GPS나 위치 메시지를 받아야 한다 (늦음과 오차가 있다).
  촬영 용도에는 충분하고, 드론이 시험 대상이 되면 바꾼다.

  | 누가 | 로봇 위치 | 어떻게 |
  |---|---|---|
  | 드론 | 참값 | 같은 프로세스에서 MuJoCo 상태를 직접 읽음 (늦음 없음) |
  | 차 (별도 프로세스) | 참값 (양보 판단) | 러너가 표준 입력 파이프로 `ROBOT x y`를 20 Hz로 보냄 (최대 약 0.1초 늦음, 아래 "시나리오에서 차 여러 대 돌리기"의 "차 프로세스의 통로") |
  | 로봇 보행기, 차 감시 | 로봇 자기 추정값 | 관절, IMU, 발 센서로 스스로 추정 (참값은 모름) |
  | 렌더러 (Godot, RViz) | 참값 | 중립 렌더 스트림의 `/tf` 토픽 |

- **proxy에 가깝지만 딱 붙지는 않는다**: 목표 지점은 로봇 위치와 방향만으로 정해지고 (로봇 뒤 2.5 m, 위 2 m), 물리 세계에 없어 로봇과 부딪히지 않고 로봇도 드론의 영향을 받지 않는다.
  그러나 위치를 "로봇 + 고정 오프셋"으로 바로 정하지 않고, 자기 위치와 속도를 가지고 속도·가속도 제한 안에서 목표를 따라간다 (영화 촬영용 카메라 크레인처럼 관성이 있다).
  그래서 로봇이 출발하거나 멈추면 조금 늦게 따라가고 (오차 평균 0.15 m, 최대 0.68 m), 가속도에서 기울기가 나온다.
- **나중에 바꿀 것**: 물리를 넣으면 목표 지점 정하기는 같아도 드론이 스스로 추력을 내서 가야 한다 (자세 제어기, 프로펠러 4개, 무게와 바람에 따른 흔들림).
  러너를 나누면 드론을 별도 프로세스로 빼고 로봇 위치를 토픽으로 구독한다 (렌더 스트림 `/tf` 참값, 또는 로봇이 내보내는 추정 위치). 더 실제처럼 하려면 드론 카메라로 로봇을 찾는 추적기를 둔다.
- **Godot**: V로 드론 시점 (드론 자리에서 로봇 몸통을 본다)을 켜고 끈다. 장면에 드론이 있을 때만 안내 문구에 나온다.
- **MOP**: `drone_follow_err_mean_m`, `drone_follow_err_max_m` (목표 지점과의 거리), `drone_speed_max_mps`, `drone_tilt_max_deg`. 기록 `timeseries`에 `drone_pos`, `drone_quat_xyzw`.
- **결과** (`two_cars_cross`, 차와 함께 실시간): 따라가기 오차 평균 0.15 m, 최대 0.68 m, 최고 속도 0.95 m/s, 최대 기울기 11.6°. 드론이 로봇 뒤 약 2.6 m, 위 2.0 m를 따라갔고
  로봇 결과 (18.0초에 서고 34.6초에 걸어 16.2 m)와 차 늦음 (0.16 / 0.22초)은 그대로다. 시험: `test_render_stream.py`의 `test_drone_follows_and_streams`.

## 넓은 지형: 로봇을 따라다니는 지형 창

```bash
python -m sim.runner scenarios/footprints_free.yaml --rviz   # 20 x 20 m 세계 지도, 좌회전하며 자유 보행 + 발자국
python conformance/test_terrain_window.py                     # 창 시험
```

- MuJoCo heightfield는 크기가 모델 생성 때 고정된다. 그래서 세계 지도(`terrain.size`)는 Terrain Map Service가 들고 있고,
  MuJoCo에는 로봇 주변 창(`terrain.window`, 반폭)만 올린다. 로봇이 창 중심에서 `window_trigger`(기본 1 m)보다 멀어지면
  창을 `window_snap`(기본 1 m) 단위로 옮겨 다시 채운다. 격자 칸의 정수배로만 옮기므로 발밑 높이는 그대로다.
- 지형 geom은 mocap 바디에 붙여 옮긴다. 월드에 붙인 geom의 위치만 바꾸면, MuJoCo가 모델 생성 때 계산한 충돌 경계
  상자가 남아 처음 창 밖으로 나간 발의 접촉을 놓친다 (확인 후 수정, `test_window_matches_full_world_on_flat`).
- 평지에서 창 모드와 세계 지도 전체 모드의 궤적이 부동소수점 수준(1e-13 m)으로 같다. 요철 지형은 보행이 혼돈적이라
  (초기 위치 1e-9 m 차이로도 끝 위치가 0.5 m 달라짐) 창 좌표의 미세한 차이로 결과가 조금 다를 수 있다.
- 렌더러도 세계 지도가 크면 로봇 주변만 그린다 (MuJoCo 렌더러 반폭 4 m, RViz는 원래 해상도로 그릴 수 있는 크기).
  스트림 계약(월드 좌표의 매니페스트와 지형 패치)은 그대로다.
- `terrain.window`가 없으면 창 = 세계 지도 전체 (기존 시나리오 그대로).

## Chrono 연동 (두 번째 물리엔진, 문서 §5)

```bash
python -m sim.runner scenarios/vehicle_crossing.yaml --rviz        # 단단한 흙: 자국 약 5.5 cm (지형을 보지 않는 보행기: 첫 자국에 걸림)
python -m sim.runner scenarios/vehicle_crossing_lidar.yaml --godot # 같은 시나리오, 지형 인지 보행기 (시연용: 두 자국을 넘음, 5.04 m)
python -m sim.runner scenarios/vehicle_crossing_soft.yaml --rviz   # 무른 흙: 자국 약 15 cm
python -m sim.runner scenarios/hmmwv_follow.yaml --rviz            # HMMWV 뒤를 따라 왼발이 바퀴 자국 안을 걷기
python -m sim.runner scenarios/footprints.yaml --rviz              # 로봇 발자국 (HMMWV 없이 Chrono를 변형 지면 계산기로만)
python conformance/test_cosim.py                                   # 연동 시험 (약 50초)
python -m sim.runner scenarios/footprints.yaml --set chrono.scm.soil.bekker_kphi=2e7   # 값 바꿔 실행
python -m sim.sweep scenarios/footprints.yaml --param chrono.scm.soil.bekker_kphi --values 2e6 1e7 5e7   # 스윕 비교표
```

**맵 서버와 Chrono: 지형을 누가 쓰나** (2026-10-26, 맵 서버 3단계 3c. 자세한 것은 [`docs/map_server.md`](docs/map_server.md) 8절 "3c 결과")

`--map-server`로 돌리면 **지형을 쓰는 권한이 시뮬레이터에서 Chrono로 옮겨 간다.** 물리 결과는 예전과 비트 단위로 같고, 바뀐 것은 지형이
가는 길이다. 이 구조가 4단계(물리 프로세스 여럿)의 바탕이다.

```
3c 전:  Chrono ──(소켓: 바뀐 흙 노드)──▶ 시뮬레이터 ──(쓰기, 쓴 쪽 "sim")──▶ 맵 서버 ──▶ 다른 클라이언트
3c 후:  Chrono ──(TCP 입구: SCM 영역의 소유자로 직접 쓰기)──────────────▶ 맵 서버 ──▶ 시뮬레이터, 렌더러, 관찰자
        Chrono ──(소켓: 시각 맞추기, 차량 포즈, "어디까지 썼다")──▶ 시뮬레이터
```
- Chrono는 원래도 별도 프로세스(`chrono` 환경, Python 3.12)였지만 지형은 시뮬레이터를 거쳐 갔다. 이제는 Chrono가 SCM 영역의 소유 선언과
  쓰기를 직접 하고(맵 서버 기록에 `chrono/own`, `chrono/set`), 시뮬레이터는 운용자 편집·렌더러처럼 서버에서 **받는 쪽**이다.
- Chrono 환경은 ROS2(Humble, Python 3.10)를 쓸 수 없어서 맵 서버에 **TCP 입구**(127.0.0.1 전용, 같은 JSON 규약)를 두었다. ROS2 없는 다른
  엔진(게임 엔진, 다른 PC의 도구)도 같은 길로 붙을 수 있다.
- 그대로인 것: Chrono는 여전히 시뮬레이터가 띄우고, 시각 맞추기(0.04 s)와 차량 포즈는 소켓으로 간다. 시뮬레이터는 Chrono의 지형 변경을
  붙잡아 두었다가 예전과 같은 교환 시각에 받아 넣는다 (그래서 물리가 보는 시각과 값이 같다. 기다린 시간은 MOP `map_partner_wait_max_ms`,
  수 ms). Chrono 변경은 재현 시나리오와 받은 변경 MOP에 넣지 않는다 (물리를 다시 돌리면 다시 나온다).
- **의미**: 예를 들어 HMMWV 두 대를 서로 다른 Chrono 프로세스로, 로봇을 또 다른 프로세스로 돌릴 때, 예전 구조면 모든 지형이 시뮬레이터
  하나를 거친다 (병목이자 단일 고장점). 이제는 물리 엔진마다 자기 영역을 지도 하나에 직접 쓰고, 다른 프로세스는 그 지도에서 모두의 자국을
  받는다 ("물리 엔진마다 자기 땅의 주인, 지도는 하나").
- **받은 변경도 SCM에 넣는다** (2026-10-31): 아래 "받은 변경을 SCM에 넣는 의미".
- 확인: `python -m sim.runner scenarios/vehicle_crossing.yaml --map-server` (MOP `map_partner_wait_max_ms`, `map_received_changes 0`,
  실행 폴더 `map_updates.json`의 `counts`가 `chrono/own`, `chrono/set`), `python conformance/test_map_chrono.py`.

**받은 변경을 SCM에 넣는 의미** (2026-10-31. 자세한 것은 [`docs/map_server.md`](docs/map_server.md) 8절 "SCM에 넣기")

지도와 Chrono의 흙(SCM)을 **같은 지형으로 맞추는 일**이다. 지도는 로봇(MuJoCo)과 렌더러가 보는 높이 격자이고, SCM은 HMMWV 바퀴가 실제로 밟는 지면이다.
전에는 정보가 SCM -> 지도 한 방향이라, 운용자가 지도에 넣은 편집을 SCM이 몰랐다. 로봇과 차량이 같은 칸에서 서로 다른 땅을 밟았다.

```
전:  SCM ──▶ 지도 ──▶ 로봇, 렌더러
     운용자 ──▶ 지도  (SCM은 모름)

후:  SCM ──▶ 지도 ──▶ 로봇, 렌더러
     운용자 ──▶ 지도 ──▶ 시뮬레이터 ──▶ SCM
```

예: 처음 높이 0 cm인 바퀴 자리에 운용자가 5 cm 판을 올리고, 그 칸을 HMMWV 왼쪽 바퀴가 지나간다 (`conformance/test_map_chrono.py`).

```
전 (SCM이 판을 모름)                        후 (SCM도 판을 앎)
 +5 |  ▓▓▓▓▓  지도: 올린 판                  +5 |  ▓▓▓▓▓  지도와 SCM 모두 판
  0 |───────  SCM이 아는 땅: 평지             0 |
 -4 |  ░░░░░  평지에서 눌린 자국 -> 판을 덮음      |  ░░░░░  판 위에서 눌린 자국 (-0.3)
```

| | 전 | 후 |
|---|---|---|
| 바퀴가 밟는 땅 | 0 cm | **+5 cm** |
| 눌린 깊이 | 약 4.2 cm | 약 5.3 cm (넣은 판은 새 흙이라 더 무르다) |
| 남은 자국 높이 | **−4.2 cm** (판이 지워짐) | **−0.3 cm** (판 높이만큼 바닥이 올라옴) |
| 차체 높이 변화 | −0.2 cm (사실상 없음) | **+1.0 cm** |

- 차체가 5 cm가 아니라 1.0 cm만 오르는 것은 왼쪽 바퀴만 판을 밟기 때문이다 (차체 중심은 양쪽의 가운데). 흙, 타이어, 서스펜션이 눌린 만큼 더 줄어든다.
- 쉬워 보이지만 까다로운 점:
  - **재현**: 받자마자 넣으면 벽시계에 따라 결과가 달라진다. 넣는 시각을 시뮬레이터가 시뮬레이션 시각으로 정해 다음 교환 요청에 싣는다 (실행 = 재현, 비트 동일).
  - **미리 계산**: 시뮬레이터가 다음 구간을 미리 요청하므로, 편집이 들어온 순간 Chrono는 편집을 모른 채 계산 중일 수 있다. Chrono는 SCM에 실제로
    넣은 번호까지만 안다고 알리고, 그 사이의 쓰기는 서버가 엇갈린 편집 규칙(rebase)으로 맞춘다.
  - **더 판 곳을 덮지 않기**: `add`(둔덕 등)는 절대 높이가 아니라 "지금 SCM 높이 + 변화량"으로 Chrono가 그 자리에서 계산한다.
- **4단계에 필요한 이유**: 뒤 차량이 앞 차량의 자국을 밟으려면 `Chrono A의 SCM -> 지도 -> Chrono B의 SCM` 길이 있어야 한다. 뒤쪽 화살표가 이 작업이다.
- **아직 높이만이다**: 한 번 다져진 자리는 단단한데, 넣은 노드는 다짐 이력이 없는 새 흙이다.

  | | 높이 | 단단함 |
  |---|---|---|
  | 앞 차량이 실제로 지나간 자국 | −5 cm | 다져져서 단단함 |
  | 지금 뒤 차량의 SCM에 넣은 자국 | −5 cm | 새 흙이라 무름 (시험에서 이어 누른 자리의 약 70배 가라앉음) |

  운용자의 둔덕이나 메우기는 새로 쌓은 흙이라 이것으로 충분하다. 차량끼리 자국을 넘기려면 다짐 상태도 넘겨야 한다: 이번 작업은 "같은 모양의 땅"까지이고,
  "같은 단단함의 땅"이 다음 일이다 (아래 "맵 서버와 SCM 다짐 전달").

**로봇 발자국은 두 가지** (2026-10-26 정리). 시나리오에 따라 계산하는 곳과 지도에 들어가는지가 다르다.

| | Chrono 발자국 | 차량 바퀴 자국 | MuJoCo 안 무른 흙 |
|---|---|---|---|
| 시나리오 | `footprints`, `footprints_free`, `dis_footprints` (`chrono.robot_feet`) | `vehicle_crossing` 등 (`chrono.vehicle`) | `soil_strip` (`foot_soil`) |
| 계산 프로세스 | Chrono (별도, 차량과 같은 SCM) | Chrono (별도) | 시뮬레이터 안 (`sim/foot_soil.py`) |
| 입력 | 시뮬레이터가 0.04 s마다 보낸 발 위치·수직 하중 | Chrono 안의 차량 | 시뮬레이터 안 |
| 로봇에 돌아오는 것 | 패인 모양 (한 방향: 흙의 힘은 안 옴) | 패인 모양 | 힘 (양방향: 침하, 마찰, 쟁기질, CoT에 드러남) |
| 패인 모양이 가는 곳 | 물리 지형 -> 맵 서버 (3c부터 Chrono가 직접) | 같음 | 자기 1 cm 침하 지도 + 화면 표시 깊이(`/sim/terrain_overlay`)만 |
| 맵 서버에 있나 | 있음 | 있음 | 없음 (물리 지형, LiDAR, 지도에 안 들어감) |

- Chrono 발자국은 흙 계산과 지형 쓰기가 Chrono 프로세스이고, 발 하중만 시뮬레이터가 보내는 입력이다 (차량 자국은 입력까지 Chrono 쪽).
- MuJoCo 안 무른 흙은 흙이 로봇을 받치는 힘을 물리 스텝마다(1 ~ 2 ms) 돌려줘야 하는 양방향이라 별도 프로세스로 떼어 내기 어렵다 (매 스텝
  주고받으면 느리고 실시간을 지키기 어렵다: 아래 "무른 흙과 로봇 발의 쌍방향 상호작용"에서 A를 고른 이유). Chrono 발자국은 한 방향이라
  0.04 s 교환으로 된다. 무른 흙 자체는 "무른 흙과 로봇 발 (`foot_soil`)" 절.
- 그래서 무른 흙 발자국은 맵 서버 밖이다. 다른 PC의 렌더러나 다른 물리 프로세스는 지도로 볼 수 없고 (Godot에 보이는 것은 시뮬레이터
  화면 스트림이라서), 지도에서 나누려면 흙 모듈이 자기 층으로 써야 한다 (설계 5단계의 `soil_holes` 층).

- **역할 분담**: Chrono = SCM 변형 지면 (+ 선택적으로 HMMWV, 로봇 발자국), MuJoCo = Go2. 로봇과 HMMWV 사이 물리 작용은 없고,
  근접은 논리 이벤트(`vehicle_near`, MOP `min_vehicle_distance_m`)로만 판정한다 (문서 §5.4).
- **프로세스**: Chrono는 `chrono` conda 환경(Python 3.12)에서 별도 프로세스로 돈다 (`cosim/chrono_server.py`).
  러너가 자동으로 띄우며, socketpair + 길이 접두 JSON(`cosim/wire.py`)으로 연결한다. python 경로는 `CHRONO_PYTHON`으로 바꿀 수 있다.
- **동기**: 0.04 s마다 차량 포즈, 0.2 s(5 Hz)마다 지형 변경분을 교환. 파이프라인 방식이라 두 엔진이 같은 구간을 동시에 계산하며 결과는 결정적이다.
- **지형**: SCM 격자 = MuJoCo 지형 격자 (해상도 같고 SCM 중심이 격자점). 바퀴 자국은 Terrain Map Service를 거쳐 MuJoCo로 들어가며,
  발 근처 셀 보류도 그대로 적용된다. SCM 영역의 기본 지형은 평평해야 한다 (시작 시 검사).
- **가시화**: HMMWV 바디는 중립 스트림에 `physics_source: Chrono`로 들어가므로 `--rviz`, `--mjviz` 어댑터 모두 수정 없이 함께 그린다.
  디버그용 `--view`(물리 모델을 직접 보여주는 MuJoCo 뷰어)에는 HMMWV가 보이지 않는다.
- **이 PC 기준 성능**: 실시간의 약 0.8배 (Chrono가 상한). `--rviz`에서는 화면이 실제 시간보다 느리게 흐르고 `late_control_steps`가 크게 나온다. 결과(결정성)에는 영향 없음.
- **결과 예 (`vehicle_crossing`)**: 규칙 기반 트롯은 5.5 cm 자국에서 뒷다리가 걸려 x≈2.2 m에서 멈춘다 (넘어지지는 않음).
  무른 흙(15 cm)에서는 첫 자국에서 넘어진다. 지형을 보지 못하는 보행기의 한계를 보여주는 시험 결과다.
- **결과 예 (`hmmwv_follow`)**: 같은 평지에서 HMMWV 유무만 바꿔 비교 (20초). 자국 때문에 전진 거리 6.20 -> 4.09 m,
  CoT 2.54 -> 6.08, 평균 몸통 롤 0.9° -> 4.7°. 넘어지지는 않음.
- **로봇 발자국 (`robot_feet`)**: MuJoCo가 네 발 위치와 지면 수직 하중(물리 스텝 평균)을 Chrono에 보내고, 발과 같은 반지름의
  대리 구가 그 힘으로 SCM 흙을 누른다. 깊이는 하중과 흙 강도로 정해진다 (kphi 1e7: 50 N -> 약 1.8 cm, 80 N -> 약 2.8 cm).
  패인 모양은 지형으로 돌아와 이후 걸음이 밟는다. 디딘 발이 그 자리에서 가라앉지는 않는다 (흙 반력을 MuJoCo로 되돌리지 않음).
  - 격자는 발 반지름(2.2 cm)보다 촘촘해야 한다 (`footprints.yaml`은 2 cm). 5 cm면 발이 격자점 사이로 빠진다.
  - `terrain.guard_radius`(발 근처 갱신 보류 반경, 기본 0.15 m)를 보폭보다 작게(0.06 m) 해야 로봇이 자기 발자국을 밟는다.
  - Chrono 시간 간격은 1 ms (`chrono.step`). 2 ms면 작은 발 접촉에서 대리 구가 떨다가 순간적으로 박혀 -15 cm까지 판다 (수렴 확인: 1 ms = 0.5 ms).
  - 결과 (`footprints`, 15초, 흙 강도 스윕): kphi 2e6 / 1e7 / 5e7 -> 발자국 평균 2.5 / 1.2 / 0.6 cm, 최대 5.4 / 3.4 / 0.8 cm.
    전진 거리는 모두 약 4.78 m로 보행에는 영향이 거의 없다 (디딘 발이 그 자리에서 가라앉지 않으므로).
  - 진단: `CHRONO_DEBUG_FEET=1`로 실행하면 대리 구의 높이, 속도, 흙 표면 높이가 `build/chrono_server.log`에 스텝마다 기록된다.
- **로봇 몸 물리 (MuJoCo)**: 로봇도 차량처럼 다물체 동역학으로 계산한다 (Menagerie `go2.xml`).

  | 항목 | 내용 |
  |---|---|
  | 몸 구성 | 몸통 + 다리 4개의 hip·thigh·calf = 강체 13개, 질량 합 15.2 kg |
  | 관절 | 몸통 자유관절(6) + 회전관절 12개 = 18 자유도. 12개 모두 각도 한계 |
  | 운동방정식 | 질량행렬, 코리올리·원심력, 중력 (다리를 휘두르면 몸통이 반작용을 받음) |
  | 관절 손실 | 감쇠 2.0, 회전자 관성(armature) 0.01, 마찰 손실 0.2 |
  | 발 접촉 | 미끄럼·비틀림·구름 마찰(condim 6), 마찰계수 0.8, 타원 마찰 원뿔, 약간 무른 접촉(solref/solimp) |
  | 모터 | 토크 구동. 2 ms 물리 스텝마다 PD 토크를 계산해 ±23.7/45.4 Nm로 자름. 배터리 고장은 토크 상한 축소(`torque_scale`) |
  | 적분 | 2 ms, 오일러, Newton 접촉 풀이 |

  없는 것: 모터 전기 동특성(전류, 역기전력에 따른 토크-속도 곡선), 기어 백래시, 링크 탄성, 발 고무의 실제 변형(무른 접촉으로 근사).
- **흙과의 연결: 차량은 힘으로, 로봇은 모양으로만.** 차량 바퀴는 Chrono 안에서 SCM 흙과 매 스텝 힘을 주고받아 가라앉고 저항을 받는다.
  로봇은 MuJoCo의 단단한 높이지도 위를 걷고, 흙과는 아래처럼 한쪽 방향에 가깝게 연결된다.

  | 방향 | 반영 | 내용 |
  |---|---|---|
  | 로봇 발 -> 흙 | 반영 | 발 하중이 SCM으로 가서 발자국(침하)이 생김 |
  | 흙 -> 로봇 발 (힘) | 없음 | 밟는 순간 빠짐, 무르게 받쳐 줌, 흙 종류에 따른 저항이 없음 |
  | 흙 -> 로봇 발 (모양) | 늦게 반영 | 바뀐 높이가 5 Hz로 높이지도에 들어감 (발 근처는 발이 떠날 때까지 보류). 바퀴 자국이나 앞선 발자국을 나중에 밟을 때 느낌 |

  - 의미 있는 시험: 패인 길, 바퀴 자국 같은 기하 변화 위의 보행.
  - 나타나지 않는 것: 무른 흙에서의 미끄러짐, 빠짐, 에너지 소모(CoT) 증가. 위 `footprints` 스윕에서 흙 강도와 상관없이 전진 거리가 같은 이유.
  - 선택 기능으로 넣었다: 아래 "무른 흙과 로봇 발 (`foot_soil`)". 켜면 흙의 힘(침하, 마찰, 에너지)이 로봇 발에 돌아온다.
- **새 시나리오에 HMMWV 넣기**: 코드 변경 없이 시나리오에 `chrono:` 절만 추가한다. 조건(시작 시 검사): SCM 해상도 = 지형 해상도,
  SCM 중심이 지형 격자점, SCM 영역의 기본 지형이 평평, HMMWV 경로가 지형 범위 안.

## 무른 흙과 로봇 발 (선택 기능 `foot_soil`, 2026-10-11)

흙의 힘이 로봇 발에 돌아오게 하는 선택 기능이다. 시나리오에 `foot_soil` 절이 없으면 이전과 같은 단단한 접촉이다(결과 비트 동일).
흙 값과 식은 Chrono SCM(HMMWV 흙)과 같은 이름·같은 식을 쓴다.

**땅이 파이는 세 가지 경로** (헷갈리기 쉬워서 정리):

| 땅이 파이는 원인 | 계산하는 곳 | 어떤 시나리오 |
|---|---|---|
| `rut` 명령, 시나리오 `add_patch` (홈 패치) | 지형 지도 서비스(`sim/terrain_service.py`)가 정해진 모양(폭, 깊이)을 지형에 그림. 물리 계산이 아니라 지형 편집. Chrono 없음 | 모든 시나리오 (예: `dis_console.yaml`에서 콘솔 `rut`) |
| HMMWV 바퀴 자국 | Chrono SCM이 차 무게와 흙 값으로 계산해 지형에 넣음 | `chrono.vehicle`이 있는 시나리오 (`dis_chrono`, `vehicle_crossing`) |
| 로봇 발자국 | Chrono SCM 대리 구(`chrono.robot_feet`) 또는 무른 흙 모듈(`foot_soil`) (아래 표) | `footprints`, `dis_footprints` / `foot_soil`을 켠 시나리오 |

**로봇 발자국의 두 방식**:

| | Chrono 발자국 (`chrono.robot_feet`) | 무른 흙 (`foot_soil`) |
|---|---|---|
| 만든 때 | 2026-10-06 | 2026-10-11 ~ |
| 흙 계산 | Chrono SCM (별도 프로세스). MuJoCo가 발 위치·하중을 보내면 대리 구가 흙을 누름 | 이 프로젝트의 흙 모듈 (`sim/foot_soil.py`, C++ 코어 `FootSoil`). MuJoCo와 같은 프로세스에서 물리 스텝마다 계산. MuJoCo 내장 기능이 아니다 (발과 받침판의 접촉·마찰만 MuJoCo가 푼다) |
| 흙 식 | SCM | SCM과 같은 Bekker 식을 직접 적분 (SCM 기준값과 2.5 mm 안) |
| 흙 -> 로봇 발 | 모양만 늦게 (파인 지형이 MuJoCo 지형에 5 Hz로). 발은 빠지지 않음 | 힘으로: 발이 빠지고, 흙별 마찰, 쟁기질 저항 |
| 구멍이 남는 곳 | MuJoCo 지형(heightfield) 자체 -> LiDAR도 봄 | 흙 모듈의 구멍 지도 -> 물리에 쓰고 화면에는 화면 전용 토픽으로만 (LiDAR는 안 봄) |
| 무게 | 무거움 (2 cm 격자, 1 ms 스텝. HMMWV와 함께면 이 PC에서 실시간의 0.06배라 `dis_chrono`와 `dis_footprints`를 나눔) | 가벼움 (실시간 계산 시간이 오히려 줄었음) |
| 시나리오 | `footprints.yaml`, `dis_footprints.yaml` | `--set foot_soil.preset=...`를 붙인 아무 시나리오, `soil_strip.yaml` |

둘은 같은 흙을 두 번 계산하게 되어 같이 켤 수 없다. HMMWV 바퀴 자국은 Chrono로, 로봇 발이 빠지는 것은 `foot_soil`로 하는 조합은 된다
(예: `python -m sim.rt_link scenarios/dis_chrono.yaml --dis-port 3000 --dis-wait --brain shm --rviz --set foot_soil.preset=firm`).

**차 시나리오에서 로봇 발자국 보기** (2026-12-09, `two_cars_cross`에는 `foot_soil`이 없어 로봇 발은 단단한 바닥처럼 디디고 자국이 안 남는다)

```bash
python -m sim.runner scenarios/two_cars_cross.yaml --godot --set foot_soil.preset=firm --set foot_soil.soil.bekker_kphi=1.0e7
```

| 부분 | 뜻 |
|---|---|
| `--godot` | 실시간으로 돌리며 Godot 창에 그린다 (ROS2 토픽 -> 브리지 -> Godot) |
| `--set foot_soil.preset=firm` | 시나리오에 없던 `foot_soil` 절을 만들어 로봇 발 흙 계산을 켜고, 흙 값 묶음 전체를 보통 흙 (firm)으로 채운다 |
| `--set foot_soil.soil.bekker_kphi=1.0e7` | 그 묶음에서 kphi 하나만 1.0e7로 덮어쓴다 (이 시나리오 차 바퀴 흙 `vehicles.soil`과 같은 값) |

- `--set`은 이번 실행에만 적용된다 (시나리오 파일은 그대로).
- 발자국은 화면 전용 토픽 (`/sim/terrain_overlay`)으로 가서 Godot 브리지가 지형 높이에서 빼고 그린다. LiDAR와 물리 지형에는 안 들어간다.
- 이 흙에서 발자국은 약 1.4 cm로 얕다 (지형 격자 5 cm). 더 뚜렷하게 보려면 두 번째 `--set`을 빼서 보통 흙 (약 1.8 cm)으로.
- 로봇 발 흙과 지형 인지를 함께 켜면 높이 추정이 틀어지던 문제는 고쳤다 (위 "무른 흙에서 높이 추정이 계단처럼 올라갔다").
  이 설정의 시드 3개가 모두 자국을 다 건넜다 (처음에는 1개가 출발 요철에서 버둥대다 넘어졌는데, 높이 잇기의 평평함 기준을 넓혀 고쳤다).

**흙은 층이 아니라 한 종류다** (위 명령은 "단단한 땅 위에 무른 흙을 덮은 것"이 아니다)
- **땅의 모양**: MuJoCo 지형 (높이 지도)이 정한다 (요철, 차가 낸 바퀴 자국). `foot_soil`이 없으면 이 모양이 곧 단단한 바닥이다.
- **흙**: `foot_soil`을 켜면 발이 그 지형 표면에서부터 흙의 단단함만큼 파고든다 (발 아래 받침판을 내린다). 흙은 표면부터 아래로
  같은 성질이 이어진다고 보고, 밑에 단단한 바닥층은 따로 없다. 빠지는 깊이는 발이 누르는 힘과 흙의 지지력 (Bekker 식)이 같아지는 곳이다.
- **땅 밖** (2026-12-25 고침): 지형 (높이 지도) 밖에는 흙도 없다. 받침판을 10 m 아래로 치워 발이 떨어진다 (단단한 땅과 같다).
  전에는 흙 표면 함수가 인덱스를 끝값으로 잘라 땅 끝 높이를 이어 써서, 흙을 켜면 로봇이 땅 밖 허공을 그냥 걸어갔다 (화면에는 땅이 없는데).
  물리 엔진의 원칙대로 부딪힐 형상이 없으면 떨어진다: Gazebo의 높이 지도·메쉬 지형도 범위 밖에서 떨어진다 (기본 `ground_plane`과
  MuJoCo `plane`은 충돌 형상이 무한 평면이라 계속 선다). 이 프로젝트 지형은 크기가 정해진 높이 지도 (`hfield`)라 높이 지도 지형과 같다.
  `sim/foot_soil.py` `surface`, C++ 코어 `FootSoil::surface`. 시험: `test_foot_soil.py` `test_walking_off_the_terrain_falls`,
  `test_rt_core.py` `test_foot_soil_matches_runner` (땅 밖으로 떨어지는 실행도 C++ = Python).
- **넘어진 뒤 더 보기** (`--after-fall S`, `sim.runner`와 `sim.rt_link` 둘 다): 러너는 넘어짐을 알아채면 시험을 끝내서, 떨어지는 장면은 화면에
  안 보였다. `--after-fall 3`이면 넘어진 뒤 3초 더 돌리고 끝낸다 (MOP `fell_at_s`는 처음 넘어진 시각 그대로, 기본 0 = 예전처럼 바로 끝).
  ```bash
  python -m sim.runner scenarios/soft_shoe_console.yaml --godot --after-fall 3 \
      --set 'terrain.size=[5.0, 5.0]' --set 'events=[{t: 1.0, action: set_command, vx: 0.35, yaw_rate: 0.0}]' --set duration=30
  ```
  (땅 ±5 m, 1초에 0.35 m/s로 출발 -> 약 17초에 땅 끝에서 떨어진다. `sim.rt_link`도 같은 옵션. lockstep이면 정한 스텝에서 반복을 끝낸다)
- **preset과 soil**: `preset`이 흙 값 묶음 전체 (kphi, 지수 n, 마찰각 등)를 채우고, `soil`은 그중 준 값만 덮어쓴다.
  위 명령은 "마찰 등은 보통 흙과 같고 눌림에 대한 단단함만 두 배인 흙" 하나를 땅 전체에 쓴다.

  | 흙 | kphi | 로봇 발이 빠지는 깊이 (걸을 때) |
  |---|---|---|
  | hard | 2.0e7 | 약 1.0 cm |
  | firm + kphi 1.0e7 (위 명령, 차 흙과 같음) | 1.0e7 | 약 1.4 cm |
  | firm | 5.0e6 | 약 1.8 cm |
  | soft | 1.0e6 | 약 6 cm (로봇이 거의 못 걷는다) |
  | mud | 5.0e5 (마찰각 20°) | 약 10 cm (거의 못 걷는다) |

- **지역마다 다른 흙**: `foot_soil.regions`로 직사각형 구역마다 다른 흙을 줄 수 있다 (예: `soil_strip`의 x 2.0~3.5 m 진흙 띠).
  이것도 위아래 층이 아니라 땅을 옆으로 나눈 것이다.
- **차 바퀴 흙과는 별개 계산**: 차 바퀴 자국은 Chrono SCM이 `vehicles.soil`로 따로 계산한다. 로봇 발 흙에 같은 값을 준 것은
  같은 땅처럼 보이게 맞춘 것이다.

**설피 (`foot_soil.shoe`, 2026-12-13): 무른 흙에서 걷기**

```bash
python -m sim.runner scenarios/soft_shoe.yaml --godot     # 무른 흙: 설피 신고 걷다가 8초에 벗고 13초에 다시 신는다
python -m sim.rt_link scenarios/soft_shoe_console.yaml --brain ros --godot --dis-port 3000 --dis-wait   # 콘솔로 직접 (10분, 앞뒤 ±50 m)
python -m dis_console.console --sim 127.0.0.1:3000        # 다른 터미널: cmd 0.3 / shoe off / shoe on / cmd 0 / status / end
python conformance/test_foot_soil.py                      # 설피 시험 3개 포함
```

```yaml
foot_soil:
  preset: soft
  shoe: {radius: 0.06, thickness: 0.01, worn: true}   # 발 아래 지름 12 cm 원판. worn: 처음에 신고 있나
events:
  - {t: 8.0, action: set_shoe, worn: false}            # 실행 중 벗기 / 신기. DIS 콘솔: shoe off / shoe on (@T 가능)
```

*왜 맨발로 못 걷나* (평지 12초, 0.35 m/s, 지형 인지 끔)

| 흙 | 간 거리 | 공중에서 발바닥이 흙 표면 아래인 시간 | 공중에서 가장 높이 든 발바닥 | 몸통 높이 |
|---|---|---|---|---|
| 없음 | 3.75 m | 30 % | +3.0 cm | 0.265 m |
| 무른 흙 | 0.82 m | **100 %** | **-4.3 cm** | 0.200 m |
| 진흙 | 0.85 m | **100 %** | **-7.5 cm** | 0.145 m |

발이 6~10 cm 빠지고 몸통도 그만큼 내려앉아, 공중에 있어야 할 발이 흙 밖으로 한 번도 나오지 못한 채 앞으로 움직인다.
**쟁기질 (흙 속에서 발을 옆으로 밀 때의 저항)만 끄면 무른 흙에서 5.42 m**를 간다 (단단한 땅보다 멀리). 빠지는 것 자체가 아니라
흙 속에서 발을 끄는 것이 몸을 붙잡았다.

*보행을 바꿔서는 안 됐다* (무른 흙 12초): 발을 높이 들기 (12, 16 cm) 0.68~0.88 m (단단한 땅에서 16 cm면 0.13 m로 무너짐),
걸음 주기 0.5초 + 발 높이 + 서는 높이 조합 8가지 최고 1.28 m, 먼저 곧게 든 뒤 앞으로 옮기기 0.08~0.49 m,
몸을 세우고 (0.31~0.33 m) 높이 들기 + 먼저 들기 0.22~1.15 m (일부는 주저앉음). 몸통이 내려앉아 발을 다 빼지 못하고,
트롯 공중 시간 (0.18초)이 짧다.

*설피*: 사용자가 "사람은 눈길에서 발을 더 들고 특수한 신발 (설피)을 신는다"고 제안했다. 걷는 법이 아니라 발을 바꾸는 것이다.
같은 무게를 넓은 면적에 나눠 덜 빠지고, 덜 빠지니 쟁기질도 준다.

| 흙 (12초) | 맨발 | 설피 (반지름 6 cm) | 8초 시험 (`test_shoe_on_soft_and_mud`) |
|---|---|---|---|
| 무른 흙 | 0.82 m, 6.1 cm 빠짐, 쟁기질 344 J | **3.76 m, 1.0 cm, 30 J** | 0.50 -> 2.71 m |
| 진흙 | 0.85 m, 10.4 cm, 317 J | **3.74 m, 1.6 cm, 38 J** | 0.53 -> 2.62 m |

단단한 땅 (흙 계산 없음)은 3.75 m다. 설피를 신으면 무른 흙과 진흙에서도 단단한 땅과 거의 같이 걷는다.
반지름 4 cm는 무른 흙 1.87 m (시험판), 6 cm부터 충분했다. 실행 중 벗고 신기 (무른 흙, 6초에): 신고 시작해 벗으면 2.06 m,
벗고 시작해 신으면 2.36 m. 벗은 동안 가장 깊은 침하 9.9 cm, 신은 동안 1.6 cm.

*계산* (`sim/foot_soil.py`): 설피를 신으면 흙마다 따로 만든 원판용 지지력 표 (원판 면적 × Bekker 압력, 평판)를 쓰고,
쟁기질 정면 면적 = 원판 옆면 (2R × 잠긴 깊이, 두께까지) + 원판 위로 잠긴 발 구, 위 면적 = 원판 윗면 (두께보다 깊이 잠기면),
남는 구멍 = 평평한 원 (반지름 R, Godot 발자국도). 원판 바닥은 발 구 바닥과 같다고 본다. MuJoCo의 발 접촉은 그대로 발 구라,
설피는 흙 계산에만 들어간다 (단단한 땅에서는 효과 없음). 설정이 없으면 이전과 결과가 같다.

*화면*: 처음에는 흙 계산에만 넣어 로봇 발에 설피가 안 보였다 (사용자 지적). 드론과 같은 방식으로 렌더 스트림에 발마다 원판 바디
(`shoe_FL` 등, 짙은 파랑, 메쉬 `build/scene_meshes/shoe/`)를 넣었다 (`sim/foot_soil.py` `ShoeVisual`). 신은 동안은 발 구 바닥에
놓이고, 벗으면 땅속 깊이 둔다 (안 보임). Godot와 RViz가 그린다. MuJoCo 화면에는 없고, LiDAR와 물리에도 안 들어간다.
시험: `conformance/test_render_stream.py` `test_shoe_shown_and_hidden`.
C++ 코어 경로 (`sim.rt_link`)는 처음에 화면 전송기에 Chrono 차 (`sim.cosim`)만 넘겨 설피가 안 보였다 (사용자 지적). 지금은
`sim/rt_link.py` `render_source(sim)` (Chrono 차 + 설피 원판)을 넘긴다 (화면용, ROS 두뇌용 둘 다). 원판 위치는 코어 참값으로 맞춘
관리 프로세스의 발 위치 (`mirror` -> `mj_forward`), 신었나는 코어 상태 (`TruthEntry.shoe_worn`)를 따른다. `--brain ros`로 화면 없이
돌려 장면 목록에 원판 4개, `/tf`에서 8초에 숨고 13초에 다시 나타나는 것을 확인했다.

*C++ 실시간 코어* (2026-12-13, 처음에는 `sim.runner` 전용으로 두고 미뤘다가 넣었다): `rt/rt_core.cpp` `FootSoil`이 같은 계산을
같은 연산 순서로 한다. 공유 메모리 규약 (`rt/shm_layout.h`, `rt/shm.py`, 판 13 -> 14)에 설피 크기·처음 상태와 흙마다 설피용
지지력 표·쟁기질 계수 (`SoilConfig`), 흙 바꾸기 때 설피용 표 (`SoilUpdate`), 실행 중 신기·벗기 (`ShoeUpdate`, 정한 스텝부터,
흙 바꾸기와 같은 seqlock), 구멍 반지름 (`SoilStamp.radius`, 화면 발자국 모양), 그 스텝의 설피 상태 (`TruthEntry.shoe_worn`)를 더했다.
`sim.rt_link`가 표를 넘기고 `set_shoe` 이벤트·콘솔 `shoe on/off`를 코어로 보내며, 화면 설피 원판과 MOP는 코어 상태를 비춘다.
시험: `test_rt_core.py` `test_foot_soil_matches_runner`에 "설피 신고 걷다 3초에 벗고, 5초에 진흙으로 흙 바꾸고, 6초에 다시 신기"를
더했다. C++ 코어 lockstep (inproc, shm 두뇌)과 `sim.runner`가 기록 전체와 MOP (침하, 쟁기질, `shoe_worn`, `shoe_events`)까지
비트 단위로 같다. 실시간 (`python -m sim.rt_link scenarios/soft_shoe.yaml --brain shm`)도 넘어지지 않고 신기·벗기 기록이 남는다.

*한계*: 설피 무게, 발목에서의 각도, 흙이 원판 위에 쌓이는 것은 넣지 않았다.

*ROS 두뇌에서 넘어진 까닭과 고친 것* (2026-12-13)
- `sim.rt_link --brain ros` + 지형 인지로 `soft_shoe`를 실시간으로 돌리면 맨발 구간 (8~13초) 뒤에 넘어졌다 (14.2초, 17.1초, 2 / 2).
  shm 두뇌, 지형 인지 끔, 설피 계속 신음이면 넘어지지 않았다.
- **ROS 경로의 버그가 아니다**: lockstep으로 돌리면 ROS, shm, Python 러너가 똑같다 (3.266 m, 넘어짐 없음). 실시간 ROS는 처음 (0.04초)부터
  1 mm 아래로 다르다 (명령이 가끔 40~120 ms 늦음, shm은 0번). 그 차이가 설피 신은 동안 (0~8초)에는 0.3 -> 1.6 cm로 커지지 않다가,
  **맨발로 깊은 진흙에 박힌 동안 (8~12초)에는 1.6 -> 9.7 cm로 빠르게 커졌다** (혼돈적인 구간). lockstep에 명령 지연을 늘 3주기 (60 ms)
  넣어도 같은 구간에서 넘어졌다 (1 / 3). 즉 맨발 진흙 구간이 불안정해 작은 시간 차가 넘어짐으로 커진다. 실제 로봇이면 통신이 늘
  조금씩 흔들리니 이 구간은 정말 위험하다.
- **고친 것 1: 무른 흙에서 멈춰 서기** (`control/soil_monitor.py` `hold`, 아래 "무른 흙 알아채기"): 경고가 켜지면 버둥대며 걷지 않고 서서
  운용자를 기다린다.
- **고친 것 2: 설피는 발마다, 그 발이 다음에 디딜 때부터** (`fworn`): 멈춰 선 동안 맨발이 더 빠지고 (3.9 -> 8.5 cm), 그 상태에서 설피를
  신기면 박힌 발에 원판이 생겨 덮인 흙을 들어 올리는 저항이 커서 걸어 나오다 넘어졌다 (Python 러너에서도). 흙 속에 박힌 발에는
  설피를 신길 수 없으니, 발을 빼 공중에 든 뒤 다음에 디딜 때부터 바뀌게 했다 (벗기도 같다). Python과 C++ 코어 둘 다, 화면 원판도 발마다.
  공유 메모리 `TruthEntry.shoe_worn`은 비트 4가 신으라는 상태, 비트 0~3이 발마다 실제 상태다 (규약 판 15).
- 결과 (`soft_shoe`, 실시간): ROS 두뇌 0 / 3 넘어짐 (전: 2 / 2), shm 0 / 2. Python 러너 lockstep 2.66 m, 넘어짐 없음 (서 있는 동안 높이 보정 뒤). 보정 뒤 실시간 ROS 0 / 3, shm 0 / 1 다시 확인.
  멈춰 서기가 보행에 들어가므로 실시간 결과는 스캔 도착 시각에 따라 실행마다 조금 다르다 (1.8~3.0 m).

**무른 흙 알아채기 (`control/soil_monitor.py`, 2026-12-13): 로봇이 "발이 빠진다"를 알리고 운용자가 설피를 신긴다**

```bash
python -m sim.runner scenarios/soft_shoe.yaml --godot     # 8초에 설피를 벗으면 경고, 13초에 다시 신으면 꺼짐
```

로봇이 아는 값만 쓴다 (흙 종류나 실제 침하는 모른다. 무른 흙에서 틀어지기 쉬운 높이 추정도 쓰지 않는다):
- **흙 표면**: 최신 LiDAR 스캔에서 몸통 앞 0.35~0.8 m, 좌우 ±0.25 m 땅 점의 높이 (몸통 기준, IMU로 수평으로 돌림) 중앙값.
  점 높이 범위 (10~90 %)가 2.5 cm 안일 때만 (요철, 자국, 턱에서는 재지 않는다).
- **발바닥**: 디딘 발 접촉점의 몸통 기준 높이 (다리 관절, 추정기의 `rel_z`).
- **빠진 깊이** = 흙 표면 - 발바닥 - 10 mm (단단한 땅에서 잰 치우침). 앞쪽 땅은 아직 안 밟은 흙이고 발은 이미 빠진 흙이라 그 차가 침하다.
- 2초 중앙값이 3 cm를 넘으면 "무른 흙" 경고, 2 cm 아래로 내려가면 해제 (기준을 달리해 깜빡이지 않게).

*다리로 발바닥 높이를 재는 법과, 왜 높이 추정 없이 되나* (사용자와 정리): LiDAR와 고관절이 모두 몸통에 고정돼 있어,
"LiDAR -> 몸통 -> 고관절 -> 관절 각도 -> 발바닥"이 하나의 고정된 사슬이다.

```
              [몸통 중심] ── 기준점 (좌표 원점)
              /         \
   고정된 장착 위치      고관절 위치 (명세 hip_offsets)
   (앞 0.29 m, 아래 0.04 m)   │ 관절 각도 q0, q1, q2 (엔코더) + 허벅지·종아리 길이
            │                  ▼
         [LiDAR]            [발 중심] ─ 반지름 2.2 cm 아래 (중력 방향) → [발바닥 접촉점]
            │ 레이저 거리
            ▼
       [앞쪽 흙 표면]
```

1. 관절 각도와 다리 치수로 몸통 좌표의 발 중심 위치 (정기구학, `control/kinematics.py` `kin.foot`).
2. IMU 자세 (회전 R)로 돌려 중력 방향 높이로. 발 중심에서 반지름만큼 아래가 접촉점: `rel_z = (R @ (발 위치 + 아래로 r))[2]` (`control/estimator.py`).
3. 발 힘 20 N 넘는 디딘 발만 평균 -> "몸통이 발바닥보다 얼마나 위인가".
4. LiDAR 점도 장착 위치 (`specs/go2_sensors.yaml`)로 몸통 좌표에 옮기고 같은 IMU 자세로 수평을 맞춘다. 둘이 같은 잣대에 놓여 바로 뺀다.

둘 다 몸통 기준으로 같은 순간에 재므로 몸통이 지구 어디에 있는지 (odom 높이)는 몰라도 된다. 몸통이 같이 가라앉아도 사슬 안의
상대 위치는 맞다. 필요한 것: 장착 보정 (LiDAR 각도 1° 오차면 0.5 m 앞 땅이 약 0.9 cm 틀어진다. 실제 로봇은 캘리브레이션),
같은 순간 (0.15초 넘은 스캔은 안 씀), 남는 일정한 치우침 (단단한 땅에서 접촉점이 LiDAR 땅보다 10 mm 낮음, 장착·모델 오차를 흡수).
한계: 다리 치수·엔코더 오차는 그대로 들어가고 (시뮬레이터는 명세와 모델이 같아 정확), 발이 비스듬히 닿아도 공의 가장 아래 점으로 본다.

*바퀴 자국은 빼고 센다* (2026-12-19): 차 흙 (kphi 1.0e7, 발 1.4 cm)에서 바퀴 자국 (약 3 cm) 안에 디딘 발이 "빠진" 것으로 보여
잘못된 경고가 났다 (`field_soft` 2번 중 1번, 그 자리에 40초 서 있었다). 자국은 LiDAR 지도에 보이고 무른 흙은 안 보이므로, 발마다
**지도에 보이는 패임** (발 둘레 0.25~0.4 m 고리의 지도 높이 중앙값 - 발 자리 지도 높이)을 빼고 센다 (`control/node.py` `_map_depression`).
- 처음에는 "앞쪽 땅 지도 높이 - 발 자리"로 했더니 무른 흙을 아예 못 잡았다 (추정 0). 무른 흙에서는 높이 추정이 조금씩 올라 지도가
  앞으로 갈수록 높게 쌓이는데, 그 기울기가 빠진 깊이와 비슷해 진짜 침하까지 지웠다. 이웃 칸끼리는 비슷한 때 스캔해 상쇄된다.
- 고리는 처음 0.15~0.25 m였다. 실제 차 바퀴 자국은 폭이 약 30 cm에 가장자리가 비스듬해 0.25~0.4 m로 넓혔다.
- 3 cm 상자 자국 4줄 (차 흙, 출발 시각 6가지): 잘못된 경고 3 / 6 -> 0 / 6. 무른 흙 추정은 그대로 (6.2 / 실제 6.5 cm).
- **멈춰 서기** (기본 켬): 경고가 켜지면 서서 기다린다 (차 감시처럼 걸음 시계에 속도 0). 운용자가 대응하고 (`shoe on` 등) 이동 명령을
  다시 보내면 (`cmd 0.3`) 걷는다. 로봇은 설피를 신었는지 모르므로 운용자의 새 명령을 "확인했다, 가라"로 받는다. 다시 걸은 뒤 5초
  (`grace_s`)는 경고가 켜져 있어도 멈추지 않는다 (깊은 구멍에서 걸어 나올 시간). 그 뒤에도 깊이 빠지면 다시 멈춘다 (설피 없이 가라고 한 경우).
  서 있는 동안 경고가 스스로 꺼지면 (덜 빠짐) 저절로 다시 걷는다 (`go_clear`). 맨발이면 서 있는 동안 더 빠져 꺼지지 않는다.
  다시 멈추는 것은 5초가 지나고, 경고가 켜져 있고, 빠진 깊이가 2초 동안 5 mm 넘게 줄지 않을 때만이다 (설피를 신고 깊은 구멍에서
  나오는 중이면 멈추지 않게).
  MOP `soil_holds`, `soil_hold_s`, `soil_hold_events` (시각, hold/go/go_clear, cm). 끄기: `controller.perception.soil_monitor: {hold: false}`.
- **서 있는 동안 높이 추정 보정**: 멈춰 선 동안 맨발이 더 빠지는데 (6초에 3 -> 9 cm) 새 디딤이 없어 높이 잇기 (`relink_new_contacts`)가 못
  잡는다. 그 채로 다시 걸으면 지도·디딜 곳 높이가 어긋나 몸이 14~17° 숙여지다 넘어졌다. 그래서 서 있는 동안 측정한 침하가 늘어난 만큼
  높이 추정 전체를 내린다 (`control/estimator.py` `shift_height`). 측정은 LiDAR 흙 표면과 다리로 하므로 높이 추정과 얽히지 않는다.
- **운용 흐름 시험** (`soft_shoe_console` 지형, 10초에 설피 벗김, 45초, lockstep):

  | 운용자 | 결과 |
  |---|---|
  | 16초 `shoe on`, 17초 `cmd 0.3` | 걸어 나감 7.26 m, 다시 멈추지 않음 (보정 전: 22초에 다시 멈추고, 저절로 출발한 뒤 32초에 넘어짐) |
  | 설피 없이 17초 `cmd 0.3`만 | 5초 걸어 본 뒤 22초에 다시 멈춤 (안전) |
  | 16초 `shoe on`만 (출발 명령 없음) | 계속 서서 기다림 |
- 지형 인지 트롯이면 켜진다. 전부 끄기: `controller.perception.soil_monitor: false`.

| 흙 (평지 12초) | 실제 침하 | 로봇의 추정 | 경고 |
|---|---|---|---|
| 흙 없음 (단단) | 0 | 0.1 cm | 없음 |
| hard / 차와 같은 흙 (1.0e7) / firm | 1.0 / 1.4 / 1.9 cm | 0.8 / 1.35 / 2.1 cm | 없음 |
| **soft / mud** | 6.8 / 8.3 cm | 7.6 / 9.5 cm | **켜짐** (서 있을 때부터, 0.36초) |
| soft + 설피 | 1.0 cm | 0.75 cm | 없음 |

- 단단한 땅의 오경보: `two_cars_cross` 출발 요철 최대 0.3 cm, 5 cm 자국 최대 2.6 cm (뒷발이 자국 안일 때), 3 cm 자국 1.7 cm. 모두 경고 없음.
  다만 5 cm 자국의 2.6 cm는 경고 기준 3 cm에 가깝다 (더 깊은 자국이면 잠깐 켜질 수 있다).
- `soft_shoe` (설피 신고 걷다 8초에 벗고 13초에 신음, 13.5초에 운용자 출발 명령): 9.18초에 경고 (3.1 cm), 9.2초에 멈춤, 13.5초에 출발,
  17.84초에 해제 (멈춰 선 동안 더 깊어진 구멍에서 나오는 데 걸림, 서 있는 동안 높이 보정 뒤). 멈춰 서기 전에는 9.16초 경고, 15.66초 해제였다.
- **어디에 나오나**: Godot 화면 상태 글 **맨 위에 빨간색으로** `!! SOFT SOIL - sink 7.0 cm !!` / `put on shoes? (shoe on)`
  (멈춰 서 있으면 `!! WARNING: SOFT SOIL - sink 7.0 cm - STOPPED !!` / `put on shoes (shoe on), then send a move command (cmd 0.3)`.
  2026-12-27: 전에는 흰 글씨로 다른 줄 사이에 있어 눈에 안 띄었다. 절벽 경고와 함께면 절벽이 위). 평소에는 `sink 2.0 cm  shoe ON` 한 줄, RViz `SOFT_SOIL|sink=7.0cm|shoe=off` (멈추면 앞에 `HOLD|`), 콘솔 `[무른 흙에서 멈춤: shoe on 뒤 cmd로 다시 출발]`,
  DIS 콘솔 주기 보고 `무른 흙! 발 7.0 cm 빠짐 (shoe on?) 설피 벗음` (운용자가 `shoe on`), MOP `soil_sink_est_mean_m`,
  `soil_sink_est_max_m`, `soil_alerts` (시각, soft/clear, cm). 상태 보고 `/sim/status`의 `soil_monitor` {sink_cm, alert, shoe}.
- **바로 알림** (2026-12-27): 전에는 콘솔에서 `status`나 `watch`를 해야 보였다. 이제 절벽 경고처럼 바뀔 때 바로 한 줄씩 나온다.
  | 곳 | 보이는 것 |
  |---|---|
  | DIS 콘솔 (`watch` 없이) | `[경고 t=5.4] 무른 흙 (발 4.7 cm 빠짐)! 멈춰 섰다. shoe on 뒤 cmd 0.3으로 다시 출발 (그냥 가려면 cmd만)`, `[알림 t=10.1] 다시 걷는다`, `[알림 t=13.4] 무른 흙 경고 해제 (발 2.2 cm 빠짐)` |
  | 시뮬레이터 터미널 | `[t=  5.32] 경고: 무른 흙 (발 3.4 cm 빠짐)`, `[t=  5.34] 무른 흙에서 멈춰 섬. 대응 (shoe on 등) 뒤 이동 명령으로 다시 출발`, `[t= 10.06] 다시 걷는다`, `[t= 13.20] 무른 흙 경고 해제 (발 2.0 cm 빠짐)` |

  콘솔의 깊이는 보고를 받은 때 (0.2초마다) 값이라 터미널 (경고가 켜진 순간)보다 조금 깊다. 설피가 없는 시나리오면 `shoe on` 안내를 빼고
  `cmd로 다시 출발`만 적는다. 경고가 풀려 저절로 다시 걸으면 터미널에 `다시 걷는다 (경고가 풀림)` (같은 프로세스 두뇌만 구분한다:
  별도 프로세스 두뇌의 보고에는 다시 걷는 까닭이 없다). 시험: `test_dis_console.py`의 `test_console_pushes_soil_and_cliff_alerts`.
- **별도 프로세스 두뇌에서도** (2026-12-13): 알아채기와 멈춰 서기는 두뇌 안에서 돈다. 두뇌가 별도 프로세스면 짧은 보고
  (`SoilMonitor.report`: 시각, 침하, 경고, 멈춤)를 보내고, 관리 프로세스가 `SoilMirror`로 상태 보고와 MOP를 다시 만든다.

  | 두뇌 | 보내는 길 |
  |---|---|
  | `sim.rt_link` inproc, `sim.runner` | 같은 프로세스라 보행기의 `SoilMonitor`를 그대로 |
  | `sim.rt_link --brain shm` | 공유 메모리 `Estimate`에 `soil_sink`, `soil_flags` (비트 0 있음, 1 경고, 2 멈춤). 규약 판 16 |
  | `sim.rt_link --brain ros`, `sim.runner --controller-node` | 토픽 `/control/soil` (JSON 문자열, 10 Hz + 경고·멈춤이 바뀔 때 바로). `typed`/`json` 메시지 형식과 상관없다 (전용 메시지를 바꾸지 않으려고) |

  lockstep `soft_shoe`에서 inproc, shm, ros, `sim.runner --controller-node`의 경고 (9.18 / 17.84초)와 멈춤·출발 (9.2 / 13.5초) 시각이 같다.
  다시 만든 기록의 깊이 값은 한 보고 늦어 조금 다르고 (멈출 때 3.1 대 3.7 cm), 저절로 출발 (`go_clear`)도 `go`로 적힌다.
  이전에는 `sim.rt_link`이면 inproc이어도 MOP에 무른 흙 기록이 빠졌다 (같이 고침).
  시험: `conformance/test_perception.py` `test_soil_monitor_estimates_sink_and_alerts`, `conformance/test_rt_core.py`
  `test_soil_monitor_reports_from_remote_brains`.

### 종합 현장 시나리오: 요철, 차, 바퀴 자국, 젖은 흙, 설피 (2026-12-19)

```bash
python -m sim.runner scenarios/field_soft.yaml --godot                     # 운용자 동작은 시나리오 이벤트로
python -m sim.runner scenarios/field_soft.yaml --godot --controller-node   # 보행 알고리즘을 ROS 노드로
# 콘솔로 직접: 운용자 이벤트를 빼고 띄운 뒤 콘솔에서 shoe on, cmd 0.25, shoe off
python -m sim.runner scenarios/field_soft.yaml --godot --dis-port 3000 --dis-wait \
    --set 'events=[{t: 1.0, action: set_command, vx: 0.35, yaw_rate: 0.0}, {t: 30.0, action: set_command, vx: 0.25, yaw_rate: 0.0}]'
python -m dis_console.console --sim 127.0.0.1:3000
```

*콘솔로 직접 하는 명령 풀이*

| 부분 | 뜻 |
|---|---|
| `python -m sim.runner scenarios/field_soft.yaml` | 시나리오 러너: 로봇 물리, 보행 알고리즘, 차 두 대 (별도 Chrono 프로세스), 맵 서버를 띄우고 시나리오대로 진행 |
| `--godot` | Godot 창에 그린다 |
| `--dis-port 3000` | UDP 3000에서 DIS 시나리오 콘솔 명령을 받는다 (사람이 명령을 넣을 수 있게 실시간) |
| `--dis-wait` | 콘솔이 접속할 때까지 시작하지 않는다 (접속하면 `콘솔 접속. 시작`) |
| `\` | 명령이 다음 줄로 이어짐 (bash) |
| `--set 'events=[...]'` | 시나리오의 `events` (시각별 이벤트 목록)를 이번 실행에만 바꾼다 (파일은 그대로). 값은 YAML로 읽으므로 목록을 그대로 쓰고, 쉘이 괄호를 건드리지 않게 작은따옴표로 감싼다 |

시나리오 파일의 이벤트는 1초 출발 (0.35 m/s), 30초 감속 (0.25 m/s), 88초 설피 신기, 88.5초 출발, 108초 설피 벗기, 150초 멈춤이다.
`--set`으로 앞의 둘만 남기면 운용자 동작 (설피 신기, 출발, 벗기, 멈춤)을 콘솔에서 직접 한다. 둘을 남기는 까닭: 없으면 로봇이 출발하지
않고, 30초 감속이 없으면 차를 기다린 뒤 빠른 걸음으로 자국을 건너다 넘어질 수 있다. 이벤트를 다 빼려면 `--set 'events=[]'` (출발부터 콘솔 `cmd 0.35`).
콘솔 순서: 약 82초에 젖은 흙 (x 15 m)에서 멈추면 `shoe on` 다음 `cmd 0.25` (출발 명령이 있어야 걷는다), x 17.5 m를 지나면 `shoe off`,
땅 끝 (x 30 m) 전에 `cmd 0`, 끝은 `end` (기록 저장). 젖은 흙에 닿은 뒤 시나리오 끝 (180초)까지 약 100초 조작할 수 있다
(처음 120초, 땅 ±20 m일 때는 조작할 시간이 모자라 늘렸다).

| 구간 | x | 일어나는 일 |
|---|---|---|
| 요철 | 0.4~2.2 m | 출발 직후 울퉁불퉁한 땅 |
| 차 길 | 6~13 m | 차 두 대가 지나가기를 LiDAR로 보고 기다렸다가 (약 18~35초) 바퀴 자국 네 줄을 건넌다 |
| 젖은 흙 | 15.0~17.5 m | 맨발로 3 cm 넘게 빠져 "무른 흙" 경고, 멈춤 (약 81~84초) -> 88초 설피, 88.5초 출발 명령 -> 건넌다 |
| 보통 흙 | 17.5 m~ | 108초에 설피를 벗고, 150초에 선다 (x 약 29 m, 땅 끝 x 30 m 전). 시나리오 180초 |

- 땅 흙은 차 바퀴 흙과 같은 kphi 1.0e7 (로봇 발자국 약 1.4 cm, Godot에 보인다). 로봇은 맨발로 시작한다.
- `sim.runner` 실시간 (차가 별도 프로세스라 실시간): 보정 후 3번 모두 넘어지지 않고, 자국에서 잘못된 경고 없이 젖은 흙 입구에서만 멈췄다가
  설피를 신고 건넜다 (18.5~19.6 m, 젖은 흙 디딤 평균 1.5~1.8 cm).
- **차 (`vehicles`)는 `sim.runner` 전용**이다. `sim.rt_link`는 별도 프로세스 차를 돌리지 않아 차 없이 진행한다 (차를 기다리지 않아 젖은 흙에
  약 60초에 닿는다). 처음에 이것을 자국의 잘못된 경고로 잘못 읽었다. 이제 `sim.rt_link`가 차가 있으면 경고를 띄운다.

*왜 진흙이 아니라 "젖은 흙"인가*: 처음에는 진흙 (mud, kphi 5e5)으로 했다. 진흙과 무른 흙 (soft, 1e6)은 단단한 땅에서 들어서는 첫 걸음에
앞발이 12~15 cm 박혔다 (경고는 2초 중앙값이라 그 뒤에 켜지고, 판단 창을 0.6초로 줄여도 박힌 뒤였다). LiDAR로는 평평하게 보여 미리
피할 수도 없다. 박힌 뒤 설피를 신겨 다시 걸으면 조합에 따라 넘어지거나 못 나왔다 (아래 표, 차 없이 lockstep 한 번씩).

| 설정 (무른 흙 경계 / 진흙 경계 / 땅 전체 무른 흙) | 무른 흙 경계 | 진흙 경계 | 전체 무른 흙 |
|---|---|---|---|
| 경고 4 cm + 물러나기 + 높이 보정 끔 | 통과 | 못 나옴 | 넘어짐 |
| 경고 4 cm + 물러나기 + 발마다 높이 보정 | 넘어짐 | 넘어짐 | 넘어짐 |
| 경고 3 cm + 물러나기 없음 + 발마다 보정 | 넘어짐 | 넘어짐 | 통과 |

깊은 구멍에서 빼내며 다시 걷는 상황은 설정을 조금만 바꿔도 결과가 뒤집혀 (혼돈적) 한 번씩으로는 가릴 수 없었다. 시도한 것 (모두 되돌림):
경고 기준 4 cm, 경고가 나면 0.15 m/s로 2.5초 물러난 뒤 서기 (앞발이 박혀 거의 안 움직임), 서 있는 동안 높이 보정을 발마다 (단단한 땅과
무른 흙 경계에서 몸 전체를 평균만큼 내리면 뒷발까지 틀어진다). 그래서 현장 시나리오의 무른 구간은 맨발로 약 3 cm 빠지는 젖은 흙 (kphi 3e6)
으로 했다: 차 없이 lockstep 7번 (설피 신기는 시각 26~32초) 넘어짐 0, 건넘 6 (1.5e6은 넘어짐 0, 건넘 4).
깊은 진흙에 박힌 발을 빼내는 걸음 (시험대를 만들어 통계로 비교, 빼내기 걸음 등)은 남은 과제다.

**무엇을 라이브러리가 하고 무엇을 직접 만들었나** (`foot_soil`): MuJoCo는 단단한 물체끼리의 접촉·마찰을 푸는 엔진이라 흙이 눌려 파이고
모양이 남는 변형 지면은 계산하지 않는다. Chrono SCM은 흙을 아래로 쏜 광선으로만 봐서 흙 속을 옆·위로 지나가는 저항이 없다.
그래서 흙 쪽은 직접 만들고, 접촉·마찰만 MuJoCo에 맡겼다.

| 하는 일 | 누가 |
|---|---|
| 발과 받침판 사이 접촉력, 마찰 (안정적으로 풀어야 하는 부분) | MuJoCo |
| 받침판을 얼마나 내릴지 (발이 누르는 힘 vs 흙 지지력. Bekker 식 적분, 소성 침하) | 직접 코딩한 흙 모듈 |
| 발을 든 자리에 구멍 남기기, 다시 디디면 구멍 바닥부터 받치기 | 흙 모듈 (구멍 지도) |
| 흙 속을 지나가는 발의 저항 (쟁기질, 수평·위) | 흙 모듈 (MuJoCo 외력 칸에 넣음) |
| 흙별 마찰, 지역별 흙, 실행 중 흙 바꾸기 | 흙 모듈 (받침판 마찰계수를 바꿈) |
| 화면에 구멍 보이기 | 흙 모듈이 화면 전용 토픽으로 보냄 -> RViz·MuJoCo 화면이 그림 (MuJoCo 지형 자체는 파이지 않아 LiDAR는 안 봄) |

흙 식의 모양과 흙 값 이름은 SCM을 따랐고, 맞는지는 Chrono SCM으로 잰 기준값으로 확인했다 (2.5 mm 안).
처음에는 흙 힘을 발에 직접 거는 방식으로 만들었는데 2 ms 스텝에서 불안정해(단단한 흙에서도 걷지 못함), 어려운 접촉·마찰은 MuJoCo에
맡기고 흙 모듈은 받침판 높이만 조절하는 지금 방식으로 바꿨다 (Chrono 발 대리 구와 같은 생각).

쟁기질 (수평·위, 직접 코딩):

| | 내용 |
|---|---|
| 언제 | 발이 흙 표면(구멍 포함) 아래로 잠긴 채 움직일 때 |
| 수평 | 잠긴 부분의 정면 면적(원의 활꼴) × 그 깊이의 Bekker 압력 × `plow_ratio`, 수평 속도의 반대 방향 |
| 위쪽 | 흙에 덮인 윗면을 위에서 본 면적 × 같은 압력 × `plow_ratio`, 올라가는 속도의 반대 방향. 자기 구멍 안에서 곧게 빼면 0 |
| 아래쪽 | 쟁기질이 아니라 받침판(MuJoCo 접촉)이 맡음 |
| 안정화 | 한 스텝에 그 방향 발 끝 속도를 0으로 만드는 힘(유효 질량 × 속도 / dt)을 넘지 않게 자름. 유효 질량은 MuJoCo 자코비안(`mj_jac`)과 질량행렬 풀이(`mj_solveM`)로 계산 |
| 거는 방법 | 계산한 힘을 MuJoCo 외력 칸(`qfrc_applied`)에 넣어 다음 스텝에 반영 |

바탕은 입상 매질 다리 운동의 저항력 이론(RFT)에서 "깊이에 따라 커지고 방향에 따라 다른 저항"이라는 꼴만 빌려 왔다. 크기를 정하는
`plow_ratio`(기본 1)는 실측이나 다른 기준으로 맞추지 않았으므로 무른 흙 결과는 비율 0.25~1 범위로 보고한다 (아래).
MuJoCo는 여기서도 계산 도구(자코비안, 질량행렬, 외력 칸)만 제공한다.

```bash
python -m sim.runner scenarios/flat_trot.yaml --set foot_soil.preset=firm          # hard / firm / soft / mud (DIS 흙 프리셋과 같음)
python -m sim.runner scenarios/rough_rut.yaml --set foot_soil.preset=soft --rviz
python -m sim.sweep scenarios/flat_trot.yaml --param foot_soil.soil.bekker_kphi --values 2e7 5e6 2e6 1e6 --set foot_soil.preset=firm
python conformance/test_foot_soil.py                                                # 시험 (약 20초)
~/miniconda3/envs/chrono/bin/python scripts/scm_foot_static.py                     # SCM 기준값 다시 만들기 (약 1분)
```
```yaml
foot_soil:
  preset: firm            # 프리셋 (dis_console/protocol.py SOIL_PRESETS)
  soil: {bekker_kphi: 2.0e6}   # 프리셋 값 덮어쓰기 (bekker_kc, bekker_n, cohesion, friction_deg, janosi_shear, elastic_k, damping_r)
  plow_ratio: 1.0         # 쟁기질 저항 비율 (0이면 끔)
```

**프리셋이 로봇에게 어느 정도인가** (DIS 흙 프리셋과 같은 값. 원래 HMMWV 바퀴 자국 깊이로 정한 것이라, 작은 로봇 발에는 이름보다 무르다)

| 프리셋 | kphi, 마찰각 | HMMWV 자국 | 발 정지 침하 (37 N / 75 N) | 걸을 때 디딤 평균 | 대략 |
|---|---|---|---|---|---|
| `hard` | 2e7, 30° | 1.8 cm | 0.7 / 1.0 cm | 1.0 cm | 다져진 흙길 |
| `firm` | 5e6, 30° | 5.5 cm | 1.5 / 2.2 cm | 1.8 cm | 보통 흙 (로봇 시험의 "무른 흙"은 여기서 시작) |
| `soft` | 1e6, 30° | 15 cm | 4.1 / 7.2 cm | 6.0 cm | 갓 쌓인 눈, 아주 무른 모래 |
| `mud` | 5e5, 20° | 더 깊음 | 7.1 / 12.9 cm | 10.3 cm | 젖은 진흙 (미끄러움) |

- 정지 침하는 지지력 식(SCM과 같은 식)으로 발 하중 37 N(네 발로 섬)과 75 N(트롯 디딤, 두 발)에서 계산, 걸을 때는 flat_trot 시드 5개 평균.
- `soft`에서 흙을 보지 못하는 트롯은 발이 고르지 않게(2~16 cm) 빠지며 몸이 틀어지고 거의 멈춘다. 몸통은 약 10 cm 가라앉는다
  (0.265 -> 0.16~0.20 m). 중간 정도의 무른 흙을 보려면 `--set foot_soil.soil.bekker_kphi=3e6`처럼 값을 직접 준다.
- `flat_trot`은 8초에 왼쪽으로 도는 명령이 있어 단단한 지형에서도 8초 뒤에는 돈다 (흙 때문이 아니다).

**작동 방식** (`sim/foot_soil.py`): 발마다 보이지 않는 "흙 받침판"(mocap 상자)을 두고, 발은 단단한 지형 대신 이 판에 닿는다
(발·정강이와 지형의 충돌은 끈다. 다른 충돌은 그대로). 발과 판의 접촉·마찰은 MuJoCo가 풀고, 판의 높이를 흙 식이 정한다.
Chrono의 발 대리 구와 같은 생각이다.

| 효과 | 식 |
|---|---|
| 침하 | 깊이 z까지 들어간 발 구의 지지력 F_b(z) = 구 아래 각 점의 Bekker 압력 (kc/b + kphi)·s^n을 접촉 원 위로 적분 (SCM과 같은 식). 발이 누르는 힘(MuJoCo 접촉력)이 지금 깊이의 지지력보다 크면 판이 내려간다 (소성, 되돌아오지 않음). 속도는 감쇠 (F - F_b)/(damping_r·면적) |
| 구멍 | 발을 든 자리에 구 모양 구멍이 남고(1 cm 칸 소성 지도), 다시 디디면 구멍 바닥부터 받친다 |
| 마찰 | 판 마찰계수 = tanφ (흙 내부 마찰각): 30° 흙 0.58, 진흙 20° 0.36 (단단한 지형 0.8) |
| 에너지 | 발이 가라앉는 동안의 일은 흙에 흡수된다 -> CoT |
| 쟁기질 | 흙 표면(구멍 포함) 아래로 잠긴 발이 옆이나 위로 움직이면 흙을 밀어낸다. 수평: 잠긴 정면 활꼴 면적, 위: 흙에 덮인 윗면(적도 위 잠긴 띠)을 위에서 본 면적. 각각 그 방향 속도의 반대로, 크기 = 면적 × 그 깊이의 Bekker 압력 × `plow_ratio`(기본 1). 깊이에 따라 커진다 (입상 매질 저항력 이론 RFT와 같은 꼴). 걸을 때처럼 발이 대각선으로 빠져나오면 구멍 앞벽을 밀고(수평) 그 위 흙을 들어 올린다(위). 자기 구멍 안에서 곧게 위로 빼면 위에 흙이 없어 0. 아래로 가는 성분은 받침판이 맡는다. 명시적 힘이라 한 스텝에 그 방향 발 끝 속도를 0으로 만드는 힘(유효 질량 × 속도 / dt)을 넘지 않게 자른다 (튕김 없이 안정) |
| 발 힘 센서, 접촉 | 판과의 접촉력 (로봇 상태 메시지의 foot_force, 기록의 contact) |
| MOP | `foot_sink_mean_m`, `foot_sink_max_m` (디딤 침하), `foot_slip_mean_m` (디딘 자리에서 미끄러진 거리), `plow_work_j` (쟁기질로 흙에 준 일), `plow_work_up_j` (그중 발을 빼며 위로 든 일) |

**지역마다 다른 흙** (`foot_soil.regions`, 2026-10-17): 직사각형 지역마다 흙을 다르게 둔다 (예: 2 m 앞부터 진흙).

```bash
python -m sim.runner scenarios/soil_strip.yaml --rviz        # 보통 흙 위를 걷다 x 2.0~3.5 m 진흙 띠를 만남
python -m sim.rt_link scenarios/soil_strip.yaml --rviz       # 같은 시나리오, C++ 코어 (실시간)
```
```yaml
foot_soil:
  preset: firm                       # 기본 흙 (지역 밖)
  regions:                           # [x0, y0, x1, y1] (m). 겹치면 목록에서 나중 지역이 이긴다. 경계 포함
    - {name: mud_strip, region: [2.0, -10, 3.5, 10], preset: mud}
    - {region: [5, -1, 6, 1], soil: {bekker_kphi: 2.0e6}, plow_ratio: 0.5}   # 준 값만 기본 흙을 덮어쓴다
```
- 디딤의 흙은 디딘 순간 발 위치로 정하고 디디는 동안 그대로다. 쟁기질은 발이 지금 지나가는 곳의 흙을 쓴다.
  받침판 마찰계수는 그 흙의 tanφ로 바꾼다 (진흙 0.36, 다른 흙 0.58). 구멍 지도는 흙과 상관없이 하나다 (구멍은 모양).
- 흙은 기본 포함 4종류, 지역은 8개까지 (C++ 코어 규약). 같은 흙 값의 지역은 하나의 흙으로 합친다.
- MOP `foot_sink_by_soil`: 흙별 디딤 수와 평균 침하.
- `soil_strip` 결과 (16초, 시드 0): 보통 흙 디딤 181번 평균 1.9 cm, 진흙 띠 127번 10.2 cm. 진흙 띠에 들어가 멈춘다 (전진 2.60 m, CoT 7.5).
  `plow_ratio` 0.25면 3.26 m (띠 끝 3.5 m 앞)까지 가고 CoT 6.4. 흙을 보지 못하는 트롯이 진흙 띠를 건너지 못하는 시험이 된다.
- C++ 코어도 같은 규칙이고, 진흙 띠 시나리오도 lockstep에서 `sim.runner`와 기록·MOP(흙별 침하 포함)가 비트 단위로 같다
  (`test_foot_soil_matches_runner`). 공유 메모리 규약 12판 (흙별 지지력 표, 지역 목록, 흙별 디딤 통계).
- **화면 표시** (화면 전용, 물리 영향 없음): RViz는 지형 메쉬를 흙 지역마다 그 흙 색으로 칠하고(무를수록·미끄러울수록 짙은 갈색,
  진흙 띠는 기본 지형색보다 짙다) 지역 이름을 띄운다. MuJoCo 화면(`--mjviz`)은 지역 테두리를 그린다 (로봇 근처 ±3 m).
  두 화면의 정보판에 몸통 아래 흙 이름이 나온다 (`soil:mud_strip`). 지역은 매니페스트 `soil_regions`, 몸통 아래 흙은 상태 `soil`로 보낸다.
- **일반 터미널에서 확인**:
  ```bash
  python -m sim.runner scenarios/soil_strip.yaml --rviz      # RViz: 진흙 띠가 짙은 갈색, 이름 "mud_strip"
  python -m sim.runner scenarios/soil_strip.yaml --mjviz     # MuJoCo 화면: 진흙 띠 테두리 선 (로봇 근처 ±3 m)
  python -m sim.rt_link scenarios/soil_strip.yaml --rviz     # C++ 코어 실시간에서도 같은 표시
  python -m sim.runner scenarios/soil_strip.yaml --rviz --set 'foot_soil.regions=[{name: soft_strip, region: [2, -10, 3, 10], preset: soft}]'
  ```
  볼 것: x 2.0~3.5 m 띠가 기본 흙색보다 짙고 위에 이름이 뜬다. 정보판이 `soil:firm`에서 띠에 들어서면 `soil:mud_strip`으로 바뀐다
  (MuJoCo 화면은 왼쪽 위 글 `soil mud_strip`). 띠에서 발자국이 깊어지고 몸통이 내려가며 거의 멈춘다. 마지막 명령은 띠 이름이 `soft_strip`,
  색은 진흙보다 조금 옅다 (색은 흙이 무를수록·미끄러울수록 짙다). 목록 값은 작은따옴표로 감싼다.
  C++ 코어와 Python이 같은지, 시험:
  ```bash
  python -m sim.runner scenarios/soil_strip.yaml                 # 둘의 MOP(forward_x_m 약 2.6, foot_sink_by_soil firm 약 181번,
  python -m sim.rt_link scenarios/soil_strip.yaml --lockstep     #   mud_strip 약 127번)가 똑같아야 한다
  python conformance/test_foot_soil.py                           # 9개 (지역 규칙, 진흙 띠)
  python conformance/test_render_stream.py                       # 7개 (흙 지역 화면 표시)
  python conformance/test_rt_core.py                             # 13개, 약 3분 (진흙 띠 비트 동일, shm 두뇌 경쟁 조건 수정)
  ```
  공유 메모리 규약이 12판이라 예전에 띄운 `sim.rt_link`는 끄고 돌린다. `test_rt_core`의 shm 두뇌 시험은 다른 터미널에서 실시간 코어를
  돌리는 중에도 통과해야 한다 (아래 "lockstep shm 두뇌가 부하에서 가끔 한 스텝 어긋나던 것").

**화면 발자국** (`--rviz`, `--mjviz`): 발이 판 구멍(남은 구멍 + 지금 디딘 발)을 화면 전용 토픽 `/sim/terrain_overlay`로 보내고
렌더러가 `지형 - 구멍 깊이`로 그린다 (약 10 Hz). 물리 지형, 센서(LiDAR)가 받는 지형 패치, 지형 인지 보행은 그대로다 (시험으로 확인).
지형 격자(예: 5 cm)가 발(지름 4.4 cm)보다 거칠어 구멍은 격자 한 칸 둘레로 넓혀 그린다 (모양은 대략적, 깊이는 맞음).
예전에는 무른 흙에서 정강이가 평평한 땅을 뚫고 들어간 것처럼 보이던 것을 고쳤다.

**1단계 기준: Chrono SCM 정적 침하** (`scripts/scm_foot_static.py`, 발 대리 구 반지름 2.2 cm를 일정 하중으로 누름, 2초).
SCM 값은 격자에 민감하다: 2 cm 격자는 단단한 흙 30 N에서 0.62 cm, 1 cm 격자 0.33 cm. 0.5 cm와 0.25 cm 격자는 2 % 안이라 0.25 cm 값을 기준으로 삼았다
(지금 `footprints.yaml`의 2 cm 격자 발자국은 단단한 흙에서 실제보다 깊게 나온다).

| kphi | 30 N | 50 N | 80 N | 120 N |
|---|---|---|---|---|
| 2e7 (hard) | 0.40 / 0.65 | 0.62 / 0.84 | 0.89 / 1.06 | 1.15 / 1.32 |
| 1e7 | 0.71 / 0.92 | 1.03 / 1.20 | 1.36 / 1.54 | 1.75 / 1.94 |
| 5e6 (firm) | 1.15 / 1.32 | 1.56 / 1.75 | 2.12 / 2.32 | 2.84 / 3.03 |
| 1e6 (soft) | 3.36 / 3.55 | 5.04 / 5.22 | 7.45 / 7.61 | 10.55 / 10.67 |

(cm, SCM / 이 모델의 식). 같은 식을 적분하는데 이 모델이 0.1~0.25 cm 더 깊다 (가장 큰 차이 단단한 흙 30 N에서 2.5 mm).
Chrono 충돌 여유 두께로 맞춰 보았지만 설명되지 않아 보정 계수는 넣지 않았다.

**3단계 확인**
- 서 있는 로봇: 소성 침하가 일어서는 동안 받은 최대 하중에서의 SCM 침하와 맞는다
  (단단한 흙 0.9~1.1 cm vs SCM 0.7~0.9, 보통 1.9~2.2 vs 1.7~2.1, 무른 흙 5.1~5.8 vs 5.1~5.9).
- flat_trot 12초, 시드 0~4 평균 (쟁기질 수평·위 포함):

| 흙 | 넘어짐 | 전진 (m) | CoT | 디딤 침하 평균 / 최대 (cm) | 미끄럼 (cm) | 쟁기질 일 (그중 위) (J) |
|---|---|---|---|---|---|---|
| 단단한 지형 (옵션 없음) | 0/5 | 3.92 | 2.42 | - | - | - |
| hard (kphi 2e7) | 0/5 | 4.10 | 2.53 | 1.0 / 1.6 | 0.9 | 51 (0) |
| firm (5e6) | 0/5 | 4.32 | 2.96 | 1.8 / 4.5 | 1.0 | 110 (18) |
| kphi 2e6 | 0/5 | 0.66 | 14.48 | 3.4 / 7.5 | 1.2 | 316 (79) |
| soft (1e6) | 0/5 | 0.90 | 17.68 | 5.9 / 16.0 | 1.6 | 342 (68) |
| mud (5e5, 마찰 20°) | 0/5 | 0.75 | 20.58 | 10.3 / 17.5 | 1.8 | 319 (61) |

- 흙이 무를수록 침하와 CoT가 커진다. 흙을 보지 못하는 이 트롯은 kphi 5e6(보통 흙)까지는 걷고, 2e6 이하에서는 발이 3 cm 넘게 빠지며
  거의 나아가지 못한다 (넘어지지는 않음). 예전에는 흙 강도와 상관없이 같았다.
  단단한·보통 흙의 전진은 단단한 지형보다 조금 길다 (4.1~4.3 vs 3.9 m, 걸음 모양이 조금 달라진 결과로 보이며 원인은 따로 보지 않았다).
- 단단한 흙은 발이 반지름(2.2 cm)보다 얕게 빠져 발 위에 덮인 흙이 없으므로 위쪽 저항이 0이다.
- **쟁기질이 왜 필요했나**: 흙이 무르면 몸이 가라앉아(kphi 1e6에서 몸통 0.266 -> 0.210 m) 공중의 발이 흙 표면 아래를 지나간다
  (공중 시간 중 5e7: 5 %, 5e6: 20 %, 1e6: 86 %). 쟁기질이 없으면 발이 흙을 그냥 지나가 무른 흙에서 오히려 더 멀리 갔다
  (soft 5.30 m, CoT 3.20). 처음에는 수평 저항만 넣었고(soft 1.35 m, CoT 9.26), 발이 대각선으로 빠져나올 때 위 흙을 들어 올리는
  저항을 더했다.
- **결과를 `plow_ratio` 범위로 보고하기**: 쟁기질 비율은 아직 맞추지 않았으므로, 무른 흙 결과는 범위의 양 끝(0.25와 1)으로 돌려 함께 낸다.
  ```bash
  python -m sim.sweep scenarios/flat_trot.yaml --param foot_soil.plow_ratio --values 0.25 1 --set foot_soil.preset=soft
  # 시드 여러 개 (비율마다 따로)
  python -m sim.sweep scenarios/flat_trot.yaml --param seed --values 0 1 2 3 4 --set foot_soil.preset=soft --set foot_soil.plow_ratio=0.25
  python -m sim.sweep scenarios/flat_trot.yaml --param seed --values 0 1 2 3 4 --set foot_soil.preset=soft --set foot_soil.plow_ratio=1
  ```
  첫 명령의 결과 예 (시나리오 기본 시드 0 한 번. 2026-10-11 일반 터미널에서 잰 뒤 C++ 코어와 맞춘 계산 순서로 다시 잼):

  | plow_ratio | 전진 (m) | CoT | 측방 표류 (m) |
  |---|---|---|---|
  | 0.25 | 3.84 | 4.73 | 0.10 |
  | 1 | 0.36 | 26.90 | 0.45 |

  같은 soft 흙에서 비율만 바꿔도 "거의 정상으로 걷는다"(단단한 지형 3.92 m의 98 %)와 "거의 멈춘다"로 갈린다. 두 값 모두에서 성립하는 것은
  CoT가 단단한 지형(2.42)보다 높다는 것과 디딤 침하(평균 4~6 cm)뿐이다. 1에서 측방 표류가 큰 것은 거의 멈춘 채 몸이 틀어졌기 때문이다.
  sweep은 시드 하나만 돌므로 아래 표(시드 5개 평균)와 값이 다르다.
  flat_trot 12초, 시드 5개 평균, `plow_ratio` 0.25 ~ 1 (넘어짐은 모두 0):

  | 흙 | 전진 (m) | CoT | 디딤 침하 평균 (cm) |
  |---|---|---|---|
  | hard | 4.14 ~ 4.10 | 2.48 ~ 2.53 | 1.0 |
  | firm | 4.37 ~ 4.32 | 2.67 ~ 2.96 | 1.8 |
  | kphi 2e6 | 4.59 ~ 0.66 | 3.63 ~ 14.48 | 2.3 ~ 3.4 |
  | soft | 3.25 ~ 0.90 | 5.61 ~ 17.68 | 4.2 ~ 5.9 |
  | mud | 1.85 ~ 0.75 | 9.28 ~ 20.58 | 7.9 ~ 10.3 |

  단단한·보통 흙은 비율과 거의 상관없다 (발이 얕게 빠져 흙 속을 지나가는 일이 적다). kphi 2e6보다 무른 흙에서는 "걸을 수 있다 ~ 거의 멈춘다"
  사이로 갈리므로, 범위 양 끝에서 모두 성립하는 결론(예: soft·mud에서 CoT가 단단한 지형의 2배 이상)만 믿는다.
- **`plow_ratio`에 민감하다** (soft, 시드 5개): 0 -> 5.30 m (CoT 3.20), 0.25 -> 3.25 m (5.61), 0.5 -> 1.02 m (14.55), 1 -> 0.90 m (17.68),
  2 -> 0.86 m (17.77). 0.5 이상에서는 거의 멈춰 비슷하고, 그 아래에서 크게 달라진다. 무른 흙 결과의 절댓값은 이 값에 달려 있으므로,
  맞추기 전에는 흙끼리의 비교(순서, 경향)로 쓴다.

**시험** (`python conformance/test_foot_soil.py`, 약 25초. 2026-10-11 일반 터미널에서 모두 통과, 제 실행과 숫자까지 같음 = 결정적.
C++ 코어 지원 뒤 거부 시험은 빼고 `test_rt_core.py`의 `test_foot_soil_matches_runner`로 옮김)

| 시험 | 확인하는 것 | 그날 값 |
|---|---|---|
| `test_bearing_matches_scm_reference` | 지지력 식이 Chrono SCM 기준과 맞음 | 16개 조건에서 최대 차이 2.5 mm |
| `test_off_keeps_model` | `foot_soil`이 없으면 모델 그대로 | 받침판 없음, 발 충돌 설정 그대로 |
| `test_standing_sinkage_matches_scm` | 서 있는 로봇의 소성 침하 = 일어설 때 받은 최대 하중에서의 SCM 침하 | 예: soft 5.8 cm vs SCM 5.9 cm, firm 2.2 vs 2.05 |
| `test_holes_remain` | 발을 든 자리에 구멍이 남음 | 가장 깊은 구멍 ≈ 가장 깊은 디딤 |
| `test_walks_on_hard_and_firm_and_softer_sinks_more` | hard·firm은 걷고, 무를수록 더 빠짐 | 10초 전진: 단단한 지형 3.48, hard 3.54, firm 3.58, kphi 2e6 0.56 m |
| `test_plowing_slows_soft_soil` | 쟁기질이 무른 흙에서 전진을 줄이고, 단단한 흙에서는 위쪽 저항이 거의 0 | soft 8초 3.50 -> 0.50 m (흙에 준 일 200 J, 그중 위로 40 J), hard 위로 0.0 J |
| `test_footprints_shown_on_screen_only` | 구멍은 화면 토픽에만, 물리·센서 지형은 그대로 | 격자 점 45개, 가장 깊은 곳 9.8 cm |

시험은 8~10초만 돌아서 전진 거리가 위 표(12초)와 다르다.

**C++ 실시간 코어** (4단계, 2026-10-11): `sim.rt_link`도 `foot_soil`을 받는다. 구조는 그대로이고, 물리 스텝마다의 흙 계산
(받침판 높이, 소성 침하, 구멍 지도, 쟁기질)만 코어(`rt/rt_core.cpp` `FootSoil`) 안에서 한다.

```bash
python -m sim.rt_link scenarios/flat_trot.yaml --set foot_soil.preset=firm --rviz                  # 실시간 (C++ 코어)
python -m sim.rt_link scenarios/flat_trot.yaml --set foot_soil.preset=soft --lockstep               # lockstep (sim.runner와 비트 동일)
```

| | `sim.runner` (Python) | `sim.rt_link` (C++ 코어) |
|---|---|---|
| 받침판·소성 침하·구멍 지도·쟁기질 | `sim/foot_soil.py` `FootSoil.update` | `rt/rt_core.cpp` `FootSoil::update` (같은 알고리즘, 같은 연산 순서) |
| 지지력 표 (깊이 -> 힘, 면적) | Python이 계산 | Python이 계산해 시작 때 넘김 (공유 메모리 `cfg.soil`) |
| 흙 표면 | MuJoCo 지형 heightfield (float32) | 같은 heightfield (지형 공유 메모리로 받은 값) |
| 구멍 지도 | 사전 (1 cm 칸) | 시작 때 잡은 고정 크기 해시 표 (26만 칸, 루프 안 할당 없음. 차면 경고) |
| MOP, 화면 발자국 | 같은 프로세스 | 코어가 참값 기록(디딤 상태, 소성 침하, 디딤 통계, 쟁기질 일)과 구멍 링에 남기고 관리 프로세스가 받음 |

- **비트 동일 확인** (`test_rt_core.py` `test_foot_soil_matches_runner`): 지형 패치 이벤트가 있는 rough_rut(firm, inproc·shm·ros 세 두뇌)와
  지형 창 + 실행 중 자국 추가(soft)가 기록 전체와 흙 MOP까지 `sim.runner`와 같다. 처음 실행부터 같았다.
- 같게 하려고 Python 쪽 계산을 C와 같은 순서로 바꿨다: 흙 표면을 Terrain Map Service 원천(float64) 대신 MuJoCo heightfield(float32)에서
  읽고, 보간을 직접 쓴 이분 탐색으로, 행렬·벡터 곱을 순서를 정한 반복문으로, hypot을 sqrt로 (파이썬 math.hypot은 C와 마지막 자리가 다를 수 있다).
  결과가 조금 바뀌었다 (예: soft 시드 0 전진 0.368 -> 0.362 m). 위 표는 바꾼 뒤 다시 잰 값이다.
- **실시간 계산 시간** (flat_trot, shm 두뇌, 이 PC 기본 설정): 단단한 지형 평균 7.1 ms(최대 15.1) -> firm 3.1 ms(4.7), soft 3.6 ms(7.0).
  오히려 줄었다: 발·정강이가 지형 heightfield와 충돌 계산을 하지 않고 작은 상자 받침판과만 닿기 때문으로 보인다. 주기 초과 0, 늦은 명령 0.
  실시간 결과는 lockstep과 같았다 (firm 4.374 m, soft 0.362 m).
- 공유 메모리 규약 11판 (흙 설정, 참값의 흙 상태, 구멍 링). 지역마다 다른 흙을 넣으며 12판.

**한계와 다음 단계**
- 쟁기질 비율(`plow_ratio`)은 실측으로 맞추지 않았다 (위). 밀린 흙이 쌓이는 것, 진흙에서 발을 뽑을 때의 흡착(빨아들임)은 없다 (위로 빼는 저항은 덮인 흙을 들어 올리는 몫만).
- **쟁기질 비율을 맞추는 방법** (2026-10-11 검토, 진행하지 않음). Chrono SCM은 흙을 수직으로만 보는 모델이라(아래로 쏜 광선으로 침하 계산)
  흙 속을 옆으로 지나가는 저항의 기준이 될 수 없다.

  | 방법 | 내용 | 이 PC에서 | 정확도 |
  |---|---|---|---|
  | 문헌 범위 | 입상 매질 저항력 이론(RFT, Li·Zhang·Goldman 2013 등)에서 같은 깊이의 수평/수직 저항 비 | 바로 가능 | 범위 수준. 마른 모래류에서 수평이 수직보다 작은 쪽으로 기억하지만 값은 논문 확인 필요 |
  | 입자 시뮬레이션 (DEM) | Chrono CPU 입자 모델로 작은 모래 상자(입자 수만 개)를 만들고, 발 크기 구를 ① 아래로 눌러 Bekker 값(kphi, n)을 맞추고 ② 같은 깊이에서 옆으로 끌어 수평 저항을 잼 -> 같은 매질 안에서 비율 | 가능하지만 무거움 (한 번, 1~2시간 예상) | 마른 입상 흙에 한해 자기 일관적. 점착력 있는 진흙은 대표하지 못함 |
  | 실측 | 모래 상자에서 발 크기 구를 일정 깊이로 끌며 힘 측정, 또는 실제 Go2를 알려진 흙에서 걸려 침하·속도·전력으로 맞춤 | 장비 필요 | 가장 정확 |

  맞추기 전에는 무른 흙 결과를 흙끼리의 비교(순서, 경향)로 쓰고, 필요하면 `plow_ratio` 범위의 양 끝으로 돌려 범위로 보고한다.
- 탄성 되튐(elastic_k), Janosi 전단 변위에 따른 미끄럼(마찰은 쿨롱), 점착력, 경사·홈 벽의 옆 반력이 없다. 지역은 직사각형만 된다.
- 발자국은 화면에만 보인다 (아래 "화면 발자국"). LiDAR와 물리 지형에는 없다. Chrono 발자국(`chrono.robot_feet`)과 함께 쓸 수 없다.
- C++ 실시간 코어에서도 된다 (아래 "C++ 실시간 코어").
- 처음 구현(발에 흙 반력을 외력으로 직접 걸기)은 버렸다: 미끄럼 거리를 스프링처럼 다뤄 착지 때 앞으로 미끄러진 발이 뒤로 밀 때 힘 없이 돌아갔고,
  마찰을 명시적 힘으로 세게 주면 불안정했다 (단단한 흙에서도 걷지 못함).

## 절벽 감시 (선택 기능 `--cliff-guard`, 2026-12-25)

땅 끝에서 떨어지게 고친 뒤 (위 "땅 밖"), 로봇이 LiDAR로 앞에 땅이 끊기거나 크게 내려가는 곳을 보고 **경고하고 멈추게** 했다.
로봇 쪽 기능 (`control/cliff_guard.py`)이라 로봇이 아는 값만 쓴다: 센서 좌표 점군, 장착 위치, 추정 자세. 지형 참값은 모른다.

```bash
python -m sim.runner scenarios/soft_shoe_console.yaml --godot --cliff-guard \
    --set 'terrain.size=[5.0, 5.0]' --set 'events=[{t: 1.0, action: set_command, vx: 0.35, yaw_rate: 0.0}]' --set duration=40
```
`--cliff-guard`는 `controller.perception.cliff_guard: {}`를 넣는 것과 같다 (지형 인지가 없으면 `front_lidar`도 켠다). `sim.rt_link`도 같은 옵션.
시나리오 파일에 직접 쓰면 값도 바꿀 수 있다: `perception: {sensor: front_lidar, cliff_guard: {warn: 1.3, stop: 1.0, drop: 0.2}}`.

**어떻게 보나**: 스캔마다 몸통 앞 통로 (폭 ±0.3 m)의 점만 본다.
- 기준 땅: 바로 앞 0.35~0.6 m 점 높이의 중앙값. 여기에 점이 없으면 이미 끝에 서 있다.
- **낭떠러지** (`drop`): 그보다 먼 점 중 기준 땅보다 20 cm 넘게 낮은 점. 깊은 도랑, 계단 아래.
- **땅 끝** (`edge`): 광선이 아무것도 맞지 않으면 점이 없다. 평지면 통로로 약 2 m까지 땅 점이 찍히는데 (그보다 먼 곳은 LiDAR 줄이 성김),
  땅 점이 닿는 가장 먼 거리가 1.5 m보다 짧고 그 너머에 아무 점도 없으면 거기서 땅이 끊긴 것이다. 앞에 벽·차가 있으면 그쪽에서 점이
  돌아오므로 끊김으로 보지 않는다.
- 절벽이 1.3 m보다 가까우면 **경고**, 1.0 m보다 가까우면 **앞으로 가지 않는다** (뒤로 가기와 돌기는 받아 돌려 나올 수 있다).
  두 번 연속 스캔이면 켜고 세 번 연속 안 보이면 끈다 (걸음에 몸이 숙여져 잠깐 짧게 보이는 것을 거른다).
  끄는 거리는 더 멀다 (경고 1.5 m, 멈춤 1.1 m). 처음에는 같은 거리로 껐더니 뒤로 물러날 때 1.3 m 언저리에서 경고가 꺼졌다 켜졌다 했다.

**경고가 보이는 곳**
| 곳 | 보이는 것 |
|---|---|
| 시뮬레이터 터미널 | 바뀔 때 한 줄씩: `[t= 12.90] 경고: 앞 1.18 m에 절벽 (땅 끝)`, `[t= 13.80] 경고: 절벽 (땅 끝) 앞 0.96 m에서 멈춤. 앞으로는 못 간다 (뒤로 가거나 돌기)`, `[t= 22.20] 절벽 경고 해제` |
| Godot 화면 | 상태 글 맨 위에 경고 색으로 `!! WARNING: CLIFF AHEAD (EDGE) 0.96 m !!` + `STOPPED - forward blocked. Back up (cmd -0.2) or turn (cmd 0 0.5)` (낭떠러지면 `DROP`) |
| DIS 콘솔 | `watch`를 안 켜도 바뀔 때 바로: `[경고 t=13.8] 절벽 (땅 끝) 앞 0.96 m에서 멈췄다. 앞으로는 못 간다: cmd -0.2 (뒤로) 또는 cmd 0 0.5 (돌기)`, 해제되면 `[알림] 절벽 경고 해제` (멈춘 채 `cliff off`로 풀린 것은 `[주의] 절벽 감시가 꺼졌다`만, 2026-12-27). `status`에도 `절벽! 앞 0.96 m (땅 끝)`. 무른 흙 경고도 같은 방식 (위 "바로 알림") |
| RViz 상태 글 | `CLIFF_EDGE\|dist=0.96m\|STOPPED` |
| MOP | `cliff_events` ([시각, warn / stop / clear, 거리 m, edge / drop]), `cliff_closest_m`, `cliff_blocked_s` |

멈춘 뒤에는 콘솔에서 `cmd -0.2` (뒤로) 하거나 `cmd 0 0.5` (돌기)로 빠져나온다. `cmd 0.3`처럼 앞으로 가라고 해도 절벽이 보이는 동안은 서 있는다.

**운용자가 끄기·켜기** (DIS 콘솔 `cliff off` / `cliff on`, 이벤트 `{action: set_cliff_guard, enabled: false}`)
- `cliff off`: 운용자 책임으로 안전 기능을 끈다. 그 뒤 `cmd 0.3`이면 앞으로 가서 떨어진다. 거리는 계속 재서 화면에 보여 준다.
- `cliff on`: 다시 켠다. 절벽이 가까우면 곧바로 다시 멈춘다 (땅 끝 0.8 m 앞에서 켜니 0.1초 뒤 멈춤).
- 꺼 둔 동안 늘 보인다: Godot 맨 위 `!! CLIFF GUARD OFF (operator) - will NOT stop at edges !!  cliff 0.82 m (EDGE)`,
  콘솔 `[주의] 절벽 감시가 꺼졌다. 절벽 앞에서도 멈추지 않는다 (다시 켜기: cliff on)`와 `status`의 `[절벽 감시 꺼짐]`,
  터미널 `주의: 절벽 감시를 껐다 (운용자)`. MOP `cliff_events`에 `guard_off` / `guard_on`, `cliff_guard_off_s` (꺼 둔 시간).
  떨어졌을 때 감시를 끄고 떨어진 것인지 기록으로 안다.
- `--cliff-guard` 없이 띄운 실행에서는 거부한다 (`DENIED NO_CLIFF_GUARD`). `@T`로 예약할 수 있고, 기록 (`scenario_replay.yaml`)으로 다시 돌리면 비트 단위로 같다.
- 두뇌까지 가는 길: 이동 명령과 같은 길, 같은 시각 규칙 ("그 시각 이후 첫 로봇 상태부터"). 같은 프로세스는 바로,
  shm은 운용자 명령 고리 (`OpEntry`에 `kind`, `value`를 더함: kind 1 = 절벽 감시), ROS는 `/control/setting` (JSON `{"t", "name", "value"}`).
- 이벤트 키 이름이 `on`이 아니라 `enabled`인 까닭: YAML에서 `on: false`의 키 `on`은 참/거짓 값 (True)으로 읽힌다.
- 확인 (땅 끝 x 5 m, 13.8초 멈춤 -> 16초 `cliff off` -> 16.5초 `cmd 0.3`): 같은 프로세스, `--controller-node`, `sim.rt_link`
  (같은 프로세스 / shm / ROS) 모두 19.68초에 떨어짐. 시험: `test_dis_console.py`의 `test_cliff_guard_off_and_on`.

**결과** (lockstep)
| 지형 | 감시 없음 | `--cliff-guard` |
|---|---|---|
| 땅 끝 x 5 m (흙 / 단단한 땅) | 17초 x 5.15 m에서 떨어짐 | 12.3초 경고 (1.21 m), 13.3초 멈춤 (0.96 m), x 4.18 m에 서 있음 |
| 깊이 30 cm 도랑 (x 3 m부터) | 10.4초 도랑에 넘어짐 | 8.4초 경고 (`drop`, 1.12 m), 8.7초 멈춤, x 2.61 m |
| 평지, 요철+바퀴 자국, 바퀴 자국 건너기, 3·5 cm 자국 (각도 3가지), 요철 길 40초 | | 경고 0번 (거짓 경고 없음) |

같은 프로세스, `--brain shm`, `--brain ros`, `sim.runner --controller-node` 모두 같은 결과다. 별도 프로세스 두뇌는 보고를 보내고
(shm: `Estimate.cliff` 비트 묶음, ROS: `/control/cliff` JSON) 관리 프로세스의 `CliffMirror`가 화면·콘솔·MOP를 다시 만든다.
공유 메모리 규약은 16 -> 17 (`Estimate`의 안 쓰던 `pad` 자리에 `cliff`, `OpEntry`에 `kind`, `value`). C++ 코어를 다시 빌드해야 한다 (`python -m sim.rt_link --build`).

**정한 것**
- 멈추기만 하고 스스로 돌아 나가지는 않는다: 어디로 갈지는 운용자가 정한다 (무른 흙 멈춤과 같은 생각).
- 낮은 턱 (20 cm 미만) 내려가기는 막지 않는다: 이 보행기가 내려갈 수 있는 높이다.
- 시험: `test_perception.py`의 `test_cliff_guard_stops_before_edge_and_drop` (땅 끝·도랑에서 멈추고 뒤로 가기는 따른다),
  `test_cliff_guard_no_alarm_on_rough_and_ruts`.

## ONNX 정책 탑재

정책 = `policy.onnx` + `card.yaml`. 실행: `--policy <card.yaml>`. 카드에 없는 항목은 로봇 명세를 따른다.

| 외부 정책의 상황 | 필요한 작업 |
|---|---|
| 우리 명세대로 학습 | ONNX 교체 (카드는 복사) |
| 관측 순서/스케일, 관절 순서, PD, 기본 자세, 제어 주기가 다름 | 카드만 작성 (코드 수정 없음, `test_card_joint_reordering`으로 검증) |
| 없는 관측 항목 (높이맵, 관측 이력, 순환 신경망 상태 등) | `control/observation.py`의 `TERMS`에 함수 등록 + `control/node.py`에서 입력 추가 (로봇 상태 메시지나 센서 토픽에서 얻을 수 있는 값만) |

어느 경우든 탑재 후 `test_policy.py`(카드/ONNX 정합)와 `compare_variants.py --policy`(MOP)로 확인한다.

**정책 `go2_trot_bc_est` (현재 권장)**: 트롯 보행기를 DAgger로 모방 (11만 샘플, CPU 3 프로세스로 약 5분).
배치 구조와 같은 조건에서 학습했다: 관측은 상태 추정값(잡음 있는 센서 -> 추정기), 연결 지연은 에피소드마다 0~2주기 무작위.
교사(트롯 보행기)도 같은 추정값만 본다. 카드의 `provenance`에 관측 출처와 지연 범위가 기록된다.
- 20 ms 지연(ROS 배치)에서 평지 4.24 m, 요철 3.86 m로 넘어지지 않는다 (같은 조건의 `go2_trot_bc`는 2.33 m, 0.55 m).
- ROS 노드 실행 결과가 같은 프로세스 실행과 같다 (`test_ros_equivalence.py`).
- 여전히 관측에 방위 정보가 없어 측방 표류가 있다 (평지 -1.27 m).
- 추론 지연 p99 약 20 us (제어 주기 20 ms).

**이전 정책 `go2_trot_bc`**: 참값 관측, 지연 없이 학습. 탑재 경로 시험용으로 남겨 둔다.
- 지연 없이 참값으로 돌리면 트롯과 비슷하지만(4.11 / 4.49 m), 실제 배치 조건(추정값 + 20 ms)에서는 크게 무너진다 (위 표).
- MJX 설정 모델에서는 트롯(전진 +0.09 m)보다 영향이 크다: 전진 -0.74 m, CoT +30% (시드 8개, 약 1.8σ, 참값·지연 없음 조건).
  학습한 모델 설정에 맞춰진 정책일수록 설정 차이에 민감하다는 것이 §13.2 계층 비교를 정책마다 다시 해야 하는 이유다.

**정책 `go2_trot_bc_terrain` (실패, 탑재 경로 시험용)**: 지형 인지 트롯을 DAgger로 모방하려 했으나 **지형을 쓰지 못한다**.
관측은 `observation_perceptive`, 학습 지형은 무작위 상자형 자국. 평지 4.23 m는 걷지만 rut_crossing에서는 지형을 모르는 트롯처럼
첫 자국에서 막힌다 (1.95 m, 넘어짐). 오프라인으로 나눠 본 원인:
- 처음에는 자국을 건너는 샘플이 2~5%뿐이었다. 자국을 촘촘히 배치해 61%로 늘려도 결과가 같았다.
- 같은 데이터에서 높이 입력을 준 학생이 주지 않은 학생보다 교사 행동을 더 못 맞혔다 (자국 근처 시험 오차 0.019 vs 0.012).
  높이 입력 압축(주성분 4~16개), 직전 행동 입력 빼기(교사의 결정을 그대로 따라 하는 효과 제거)도 나아지지 않았다.
- 해석: 교사의 판단은 4 cm 칸의 미세한 높이 차, 문턱값(1.5 cm, 2 cm), 내부 기억(고른 자리, 발 든 높이)에 달려 있어
  이 규모(10만 샘플)로는 학생이 규칙을 일반화하지 못하고 과적합한다.
- 그래서 지형 사용은 보상으로 직접 배우는 강화학습(GPU)에 맡긴다 (아래 "강화학습 준비"). 관측 규약과 배치 경로는 그대로 쓴다.
- 이 정책은 규약 확정 전(기준 몸통 높이 0.30 m)에 학습해 카드의 `base_height_ref`가 명세(0.26 m)와 다르다. 카드가 우선하므로 동작은 맞다.

학습 시간 참고: 이 PC(메모리 7.7 GB, 스왑 없음)에서 작업자 5개로 돌리면 다른 프로그램과 함께 메모리가 모자라 시스템이 멈췄다.
작업자 하나가 약 0.55 GB를 쓰므로 `--workers 3`(기본값)을 권장한다.
에피소드마다 메모리가 약 100 MB씩 쌓이던 누수는 에피소드마다 `gc.collect()`, 작업자를 10 에피소드마다 새로 띄우기(`maxtasksperchild`)로 막았다.

## DIS 시나리오 콘솔 (문서 §10)

실행 중인 시뮬레이터에 운용자가 이벤트(로봇 이동 명령, 지형 변경, 고장 주입, 개체 투입, 흙 상태, 실행 제어)를 넣는 콘솔이다.
봉투와 핸드셰이크는 [DIS_test](https://github.com/danielhwani/DIS_test)(SIMAN-R 프로토타입)의 것을 그대로 쓴다.

**콘솔을 띄우는 때** (2026-12-13): 시뮬레이터는 준비하는 동안 (Godot·RViz 창이 뜨기를, 두뇌 노드가 붙기를 기다리는 10~30초)에도
콘솔 요청에 응답한다. 그래서 터미널 1을 띄우자마자 콘솔을 띄워도 된다. 전에는 이 동안 응답하지 않아 콘솔이 접속 요청을 세 번
다시 보내고 "포기 (응답 없음)"으로 끝났다 (`sim.rt_link`는 창과 두뇌를 기다린 뒤에야 받았고, `sim.runner`는 콘솔이 붙은 뒤 창과 두뇌 노드를
기다리는 동안 생존 신호를 받지 못했다). `Ros2StreamPublisher.wait_for_subscriber(tick=...)`와 두뇌 대기 루프에서 0.05초마다 콘솔을 처리한다.
그래도 "포기 (응답 없음)"이면 터미널 1을 `--dis-port 3000` 없이 띄운 것이다 (그러면 콘솔 없이 바로 시작하고 아무도 UDP 3000을 듣지 않는다.
확인: `ss -ulpn | grep :3000`). 콘솔 주소는 `--sim 127.0.0.1:3000`으로 준다 (위치 인자로 주면 "unrecognized arguments").

**`dis>`에 넣는 명령** (전체는 `help`). 좌표는 세계 좌표 m (원점 = 로봇 출발점, +x = 처음 바라본 방향).
끝에 `@T`면 시뮬레이션 시각 T에, `@+S`면 지금부터 S초 뒤에, 없으면 바로.

| 종류 | 명령 |
|---|---|
| 이동 | `cmd <vx> [yaw_rate]` (예: `cmd 0.3`, `cmd 0.3 0.5`), `stop` (= `cmd 0 0`) |
| 지형 | `rut <x> [폭] [깊이]`, `ridge <x> [폭] [높이]`, `bump <x> <y> [높이] [반지름]`, `patch <JSON>`, `ahead rut|ridge|bump <앞> ...` (로봇 정면 기준) |
| 고장 | `fault lidar <초>`, `fault link <초> [damp]`, `fault imu <초> [gyro=..] [att=..]`, `fault battery <초> [비율]`, `clear <이름>` |
| 흙·설피 | `soil <hard|firm|soft|mud>`, `shoe on` / `shoe off` (시나리오 `foot_soil.shoe`가 있을 때, 각 발이 다음에 디딜 때부터) |
| 절벽 감시 | `cliff off` / `cliff on` (`--cliff-guard`로 띄운 실행. 끄면 절벽 앞에서도 멈추지 않는다. 아래 "절벽 감시") |
| 개체 | `spawn [속도]`, `spawn ahead [간격] [속도]`, `despawn` (Chrono 차), `spawn <이름>` / `remove <이름>` (별도 프로세스 차), `drone on` / `drone off` |
| 실행 | `freeze` / `resume`, `end` (종료·기록 저장), `release` / `take` (제어권) |
| 보기 | `status` (마지막 주기 보고: 시각, 위치, 명령, 고장, 차, 무른 흙 침하·경고·멈춤, 설피), `watch` (1초마다 계속), `help`, `quit` |

설피 시험 예 (`python -m sim.rt_link scenarios/soft_shoe_console.yaml --brain ros --godot --dis-port 3000 --dis-wait`):
```
dis> cmd 0.3          # 출발 (설피 신고 서서 시작)
dis> shoe off         # 1~2초 뒤 로봇이 무른 흙을 알아채고 멈춰 선다
dis> status           # ... 무른 흙! 발 3.x cm 빠짐 (shoe on?) 설피 벗음  [무른 흙에서 멈춤: shoe on 뒤 cmd로 다시 출발]
dis> shoe on
dis> cmd 0.3          # 다시 출발 (출발 명령이 있어야 걷는다)
dis> ahead rut 1.5    # 앞 1.5 m에 자국을 만들어 넘어 보기
dis> end
```

```bash
# 터미널 1: 시뮬레이터 (--dis-port를 주면 실시간으로 돈다. --dis-wait: 콘솔이 접속할 때까지 시작하지 않음)
python -m sim.runner scenarios/dis_console.yaml --dis-port 3000 --dis-wait --rviz
# 터미널 2: 콘솔 (대화형)
python -m dis_console.console --sim 127.0.0.1:3000
dis> cmd 0.35            # 전진 0.35 m/s
dis> rut 3.0 @12         # 시뮬레이션 시각 12 s에 x = 3.0 m를 가로지르는 바퀴 자국 (폭 0.25, 깊이 0.05, 평평한 바닥)
dis> ridge 5.0           # x = 5.0 m를 가로지르는 턱 (과속방지턱 모양, 폭 0.4, 높이 0.05), 바로 적용
dis> bump 2.0 0.5        # 한 점 둔덕 (중심 (2.0, 0.5), 높이 0.05, 지름 0.4)
dis> ahead rut 1.5       # 로봇 정면 1.5 m에 진행 방향을 가로지르는 자국 (ahead bump / ridge도 같음)
dis> cmd 0.3 0.5         # 전진하며 왼쪽으로 회전
dis> status              # 마지막 주기 보고 (시각, 로봇 위치·방향, 명령, 마지막 이벤트). watch: 1초마다 계속 표시
dis> stop
dis> fault lidar 5       # 5초 동안 LiDAR 점군이 알고리즘에 오지 않음 (link / imu / battery, clear로 해제)
dis> freeze              # 일시정지 (resume로 재개), end: 시험 종료
# Chrono 시나리오: 숨겨 둔 HMMWV 투입, 흙 상태
python -m sim.runner scenarios/dis_chrono.yaml --dis-port 3000 --dis-wait --rviz
dis> cmd 0.35
dis> spawn ahead         # 차가 로봇 앞 2.5 m 지점을 먼저 지나가도록 시뮬레이터가 출발 시각을 맞춤 (spawn 4: 바로 4 m/s로 출발)
dis> soil soft           # 흙을 무르게 (hard / firm / soft / mud)
# 명령을 차례로 보내고 끝내기 (각각 완료까지 기다림)
python -m dis_console.console --send "cmd 0.35" --send "rut 3.0 @12"
# 콘솔로 조작하는 현장 (2026-11-29): 시나리오에는 지형, 로봇, 차 자리, 드론만. 로봇 명령, 차 등장, 드론 등장은 콘솔로
python -m sim.runner scenarios/console_field.yaml --dis-port 3000 --dis-wait --godot
dis> drone on            # 촬영 드론 등장 (drone off: 퇴장)
dis> cmd 0.25
dis> spawn car_a         # 별도 프로세스 차 등장 (시나리오에 start_when: console로 둔 차. 숨어 있다가 나타나 출발)
dis> spawn car_b @+2     # 지금부터 2초 뒤 (@T는 시뮬레이션 시각 T)
dis> remove car_a        # 차 퇴장 (제동하고 숨김)
# 스크립트 파일 (한 줄에 명령 하나, # 주석, sleep <초>는 벽시계로 기다림, 각 명령은 적용될 때까지 기다림)
python -m dis_console.console --sim 127.0.0.1:3000 --script scenarios/console_field.dis
```

**콘솔로 조작하는 현장** (2026-11-29, `scenarios/console_field.yaml`, `scenarios/console_field.dis`): 운용자 조작, 차 등장, 또 다른 차 등장, 드론 등장을
시나리오 파일과 소스 코드에서 떼어 콘솔 (사람이 입력하거나 스크립트)에서 정한다.
- 시나리오에는 무엇이 있을 수 있는지 (차 자리: 길과 속도, 드론 설정)만 적고 `start_when: console`로 둔다. 언제 나오는지는 콘솔이 정한다.
  - 차 (`vehicles.cars[].start_when: console`): 차 프로세스는 처음부터 떠 있지만 숨어서 (화면과 LiDAR에서 땅속 100 m) 제동하고 기다린다.
    기다리는 동안은 궤적을 보내지 않고 지도에도 쓰지 않는다 (다른 차가 고스트로 누르지 않고 지도에 자국이 생기지 않는다).
    `spawn <이름>`이면 러너가 차 프로세스 표준 입력에 `START`를 줘 나타나 출발하고, `remove <이름>`이면 `STOP`을 줘 제동하고 숨는다 (그 뒤로도 서 있는 차로 돈다).
    차 프로세스가 처음부터 떠 있어 등장이 즉시이고, 서로의 자국도 지금처럼 맞게 남는다. 고스트 재생은 늦게 시작한 궤적을 그 시각으로 바로 건너뛰어 받는다.
  - 드론 (`drone.start_when: console`): 꺼진 채 (숨김) 시작해 `drone on`이면 시작 위치 (없으면 그때의 목표 지점)에서 나타나 따라가고, `drone off`면 숨는다.
- 콘솔 메시지: `Event_CreateEntity` / `Event_RemoveEntity`에 `name` (별도 프로세스 차)과 `entity_type: DRONE`을 더했다. 이름 없는 HMMWV 요청은 예전처럼 같은 프로세스 Chrono 슬롯이다.
  거부: `NO_ENTITY_SLOT` (모르는 차), `NOT_CONSOLE` (조건 출발 `robot_in`이나 시각 출발 차), `ENTITY_ACTIVE` (이미 나옴, 예약됨), `ENTITY_NOT_ACTIVE`,
  `ENTITY_REMOVED` (뺀 차는 다시 부를 수 없다), `NO_NAME` (차 이름 없이 spawn), `NO_DRONE`, `NOT_SUPPORTED` (별도 프로세스 차의 spawn ahead).
- 주기 보고 (`status`, `watch`)에 차마다 이름과 상태 (`hidden` 나오기 전, `waiting` 조건 출발 전, `active`, `removed`)와 위치, 드론 상태 (`on` 위치 / `off`)가 나온다.
  MOP: 차마다 `started_s`, `removed_s`, 드론 `drone_events` ([시각, on | off]).
- 시간 지정: `@T` (시뮬레이션 시각 T), `@+S` (마지막 주기 보고 시각부터 S초 뒤. 주기 보고가 0.2초마다라 최대 0.2초 앞당겨질 수 있다).
- 확인 (스크립트 `console_field.dis`, 2026-11-29): drone on (0.0초), cmd 0.25, spawn car_a (14.2초), spawn car_b @+2 (16.0초), 차 감시가 16.1 ~ 32.5초 로봇을 세움,
  로봇이 자국을 건너 12.1 m, remove car_a와 drone off (61.1초), end @+5 (65.9초). 넘어지지 않음, 실시간 1.0배, 차 늦음 0.06초, 지도 대조 0.
  시험: `test_dis_console.py`의 `test_console_drone_and_vehicle_slots` (차 프로세스 없이 차 관리자 코드에 가짜 프로세스를 붙여 거부·신호·상태 보고·@+S 확인).
- 그 밖: 콘솔 `cmd`와 `/cmd_vel` (`--cmd-vel`)을 함께 쓰면 마지막에 온 것이 이긴다. 조건 출발 차 (`robot_in`)도 이제 출발 전에는 조용히 기다린다 (보이지만 지도에 쓰지 않는다).

**구조**
```
콘솔 (2/1/1)                         시뮬레이터 (1/10/0, sim/dis_server.py)
 │ Action Request-R  Request_Connection ───▶ │ 시나리오 이름, 시각, 지원 메시지
 │ Action Request-R  Event_AddTerrainPatch ─▶ │ sim.events에 예약 (시나리오 파일 events와 같은 목록)
 │◀── Action Response-R  Pending (예정 시각)   │
 │                                          │ 제어 주기에서 그 시각이 되면 적용
 │◀── Action Response-R  Complete (적용 시각)  │
 │◀── Data PDU  Report_SimStatus (0.2 s) ────  │
```
- **봉투**: DIS 7 Action Request-R(56) / Action Response-R(57) / Data PDU(20)에 JSON 페이로드. 페이로드 언어는 시나리오 관리(4, 예시값).
- **핸드셰이크**: 1초 안에 응답이 없으면 같은 Request ID로 3번까지 재전송. Pending 뒤 3초 동안 조용하면 같은 Request ID로 상태 재질의.
  시뮬레이터는 (콘솔, Request ID)를 기억해 중복이면 다시 넣지 않고 마지막 응답만 보낸다.
- **메시지**

| 메시지 | body | 동작 |
|---|---|---|
| `Request_Connection` | `role`(control / observe) | 접속. 주기 보고를 받기 시작. control은 한 콘솔만 (다른 콘솔이 갖고 있으면 `CONTROL_BUSY`) |
| `Request_ReleaseControl` | – | 제어권 내놓기 (관찰 콘솔이 됨) |
| `Event_SetCommand` | `vx`, `yaw_rate`, (`t_apply`) | 로봇 운용자 이동 명령 (가상 모드 전용. 범위 \|vx\| ≤ 1, \|yaw_rate\| ≤ 1.5) |
| `Event_AddTerrainPatch` | `patch`, (`t_apply`) | 지형 변경: bump / rough / ramp / rut (시나리오 `patches`와 같은 형식). Complete에 `robot_rel` |
| `Event_InjectFault` | `fault`, `duration`(없으면 해제까지), `params`, (`t_apply`) | 고장 주입 (아래 표) |
| `Event_ClearFault` | `fault`, (`t_apply`) | 고장 해제. 걸려 있지 않으면 거부 `FAULT_NOT_ACTIVE` |
| `Event_CreateEntity` | `entity_type`(HMMWV / DRONE), `name`(별도 프로세스 차), `speed`, `cross_ahead`, (`t_apply`) | 개체 투입. 이름 없는 HMMWV: 같은 프로세스 Chrono 슬롯 (`cross_ahead`: 로봇 앞을 지나가도록 출발 시각 자동). 이름 있으면 별도 프로세스 차, DRONE은 드론 켜기 (위 "콘솔로 조작하는 현장") |
| `Event_RemoveEntity` | `entity_type`, `name`, (`t_apply`) | 개체 제거: 제동하고 숨김 (DRONE: 드론 끄기) |
| `Event_SetSoil` | `preset`(hard/firm/soft/mud) 또는 `soil`(SCM 값 8개), (`t_apply`) | 흙 상태 (Chrono SCM, 이후 생기는 변형에 적용. 무른 흙 `foot_soil`이면 로봇 발의 기본 흙도) |
| `Event_Freeze` / `Event_Resume` | (`t_apply`) / – | 일시정지 / 재개. 재개는 바로 (정지 중에는 시뮬레이션 시각이 멈춤) |
| `Event_Stop` | (`t_apply`) | 시험 종료: 기록과 MOP 저장 (`stopped_by_console`) |
| `Report_SimStatus` (Data PDU, 0.2 s) | – | 시뮬레이션 시각, 로봇 위치·방향(시험 판정자 쪽 참값), 명령, 마지막 이벤트, 고장(남은 시간), 일시정지, 차량, 링크 상태 |
| `Report_ConsoleHeartbeat` (Data PDU, 1 s) | `seq`, `link_state` | 콘솔 -> 시뮬레이터 생존 신호 (DIS_test와 같음) |

**고장 주입** (문서 §10.2 "고장 주입", 모두 로봇 쪽 경계에서 일어난다. 알고리즘은 실제 로봇처럼 "안 온다", "다르게 온다"만 안다)

| `fault` | 콘솔 | 로봇 쪽에서 일어나는 일 |
|---|---|---|
| `lidar_blackout` | `fault lidar <초> [센서]` | LiDAR 점군이 알고리즘에 오지 않는다 (기록과 ROS 토픽에서도 빠짐). 지형 인지 보행은 이미 쌓은 지도로만 걷는다 |
| `link_loss` | `fault link <초> [damp]` | 제어 링크 두절: 로봇 상태가 알고리즘에 가지 않고 관절 명령도 오지 않는다. 로봇은 마지막 명령을 계속 실행(`hold_last`, 기본) 또는 감쇠 모드(`damp`: 위치 게인 0, 속도 게인 5로 천천히 주저앉음). 전송 중이던 명령도 잃는다 |
| `imu_bias` | `fault imu <초> [gyro=gx,gy,gz] [att=롤,피치,방향]` | IMU 각속도 편향(rad/s, 기본 방향 축 0.05)과 자세 출력 오프셋(도) |
| `battery_low` | `fault battery <초> [비율]` | 모터 토크 한계를 비율만큼 (기본 0.6, 전압 저하) |

**고장 주입 확인 순서 (일반 터미널)**

```bash
# 터미널 1: 시뮬레이터 (LiDAR 고장을 보려면 지형 인지를 켠다)
python -m sim.runner scenarios/dis_console.yaml --dis-port 3000 --dis-wait --rviz --set controller.perception.sensor=front_lidar
# 터미널 2: 콘솔
python -m dis_console.console --sim 127.0.0.1:3000
dis> cmd 0.3
dis> watch          # 1초마다 상태 표시 (고장 이름과 남은 시간)
```

고장이 걸려 있는 동안 RViz 정보판에 `FAULT:이름(남은 초)`가 빨간 글씨로 나온다.

| 순서 | 콘솔 명령 | RViz에서 볼 것 |
|---|---|---|
| 1 | `ahead rut 2` 후 바로 `fault lidar 6` | 알고리즘 지형 지도(타일)가 6초 동안 갱신되지 않는다. 이미 본 자국은 지도에 남아 피해 딛고, 새로 만든 자국은 지도에 나타나지 않는다 (비교: `fault lidar 6` 직후 `ahead rut 1.5`). 끝나면 다시 쌓인다 |
| 2 | `fault link 1` | 1초 동안 마지막 명령 자세로 굳는다. 풀린 뒤 잠깐 서 있다가 다시 걷는다 |
| 3 | `fault link 1 damp` | 다리 힘이 빠져 주저앉는다 (몸통 약 0.14 m). 풀린 뒤 약 1초에 걸쳐 일어서고 다시 걷는다 |
| 4 | `fault link 3 damp` | 배를 대고 엎드린다 (0.08~0.14 m). 넘어짐 판정 없이 일어서고, 지형 인지 보행도 다시 잘 걷는다 |
| 5 | `fault imu 5 gyro=0,0,0.3` | 알고리즘이 왼쪽으로 돌고 있다고 믿고 반대로 돌려, 실제로는 오른쪽으로 휜다. 측정: 5초 동안 방향 -10°. 해제 뒤 원래 방향(+1°)으로 돌아온다 (방향 유지는 각속도가 아니라 IMU 자세 출력 기준) |
| 6 | `fault imu 5 att=0,5,0` | 피치 5° 오프셋. 트롯은 IMU 기울기만큼 앞뒤 다리 길이를 조절해 몸통을 수평으로 맞추므로, 들렸다고 잘못 믿고 앞을 낮춰 실제로는 숙인 채 걷는다. 측정: 실제 피치 -2.9°, 알고리즘이 믿는 피치 +2.2° (수평 보정이 기울기를 일부만 따라감), 해제 후 -0.1°로 복귀. 크게 보려면 `att=0,15,0`(앞뒤), `att=10,0,0`(옆) |
| 7 | `fault battery - 0.2` → `clear battery` | 토크 한계 20%. 다리가 몸무게에 눌려 처지면 알고리즘이 일어서기로 들어가 낮은 자세로 버틴다 (거의 멈춤, 몸통 약 0.22 m). 해제하면 일어서서 다시 걷는다 (측정: 해제 뒤 6초 전진 1.2 m 이상, 방향 틀어짐 6° 이하). 0.4에서는 평지 보행에 영향이 없다. 고치기 전에는 해제 순간 다리가 튕겨 몸이 떠서 -40°~-110° 돌았다 (아래 설명) |
| 8 | 콘솔 터미널에서 Ctrl+Z | 통신 두절: 5초 뒤 터미널 1에 `DIS 통신 두절 … -> 단절 시 동작 STOP`, 로봇이 선다. `fg`로 되살리면 `DIS 링크 복구`. 명령은 자동으로 돌아오지 않으므로 `cmd 0.3`을 다시 넣는다 |

`end`로 끝내면 `runs/dis_console_<시각>/scenario_replay.yaml`로 같은 고장 세션을 그대로 다시 돌릴 수 있다
(`python -m sim.runner runs/dis_console_<시각>/scenario_replay.yaml --rviz`, 처음 실행의 `--set`은 이 파일에 이미 들어 있다).
지형 인지를 켜면 실시간의 약 0.85배로 돈다. 표의 5~7번 설명은 시뮬레이션으로 측정한 값이다 (화면 확인은 아직).

**일어서기** (알고리즘 쪽, `control/node.py`, `control/estimator.py`): 로봇 상태가 0.1 s 넘게 오지 않다가 다시 오면(링크 두절), 또는 디딘 다리가
명령보다 2 cm 넘게 눌린 상태가 쌓여 0.5초가 되면(토크 부족, 처진 시간은 더하고 괜찮은 시간은 뺀다)
- 보행을 멈추고, 지금 관절 각도에서 서 있는 자세까지 천천히(관절 최대 1 rad/s) 옮긴 뒤 0.5 s 서 있다가 보행을 처음 위상부터 다시 시작한다.
  처음에는 주저앉은 자세에서 곧바로 트롯을 이어 큰 PD 오차가 한꺼번에 걸려 고꾸라졌다 (감쇠 1초 뒤 피치 -65°, 뒤집힘).
- 상태 추정기는 공백 동안 제자리에 있었다고 보고 속도 0에서 다시 시작한다. 처음에는 끊기기 전 속도로 공백을 적분해
  3초 두절에 추정 위치가 0.7 m 튀었다 (지형 모름 보행은 위치를 안 써서 괜찮았지만 지형 인지 보행은 지도·디딜 곳이 어긋나 잘 걷지 못함).
- 다시 디딘 발은 공백 전 지면 높이에 놓는다. 엎드리면 발 하중이 사라져 기억한 접촉점을 잃는데, 지금 추정 높이로 다시 잡으면
  주저앉은 만큼(11 cm) 지면이 높다고 믿어 지형 인지 보행이 발을 뻗다 튀어 넘어졌다.
- 결과 (복구 뒤 8초 전진, 일어서는 약 1.5초 포함): 지형 인지 감쇠 3초 1.84 m (고치기 전 0.09 m 뒤 넘어짐), 감쇠 1초 1.92 m,
  마지막 명령 유지 1초 2.00 m, 지형 모름 감쇠 3초 1.86 m. 추정 오차는 모두 5 cm 이내 (`test_stand_up_after_link_loss`).
- 서 있는 자세로 옮기는 것은 관절이 따라오는 만큼만 진행한다 (명령과 측정 각도 차이 0.15 rad 넘으면 멈춤). 토크가 모자란 동안 명령이
  실제 자세에서 멀어지지 않게 해, 토크가 돌아오는 순간 튕기지 않는다.
- 배터리 저하에서 찾은 결함과 수정 (`test_battery_low_recovery`):
  - 토크 20%로 멈춰 있는 동안 트롯의 속도 보정 적분기가 오차를 상한까지 쌓았다가 해제 순간 한꺼번에 내보냈다 (와인드업).
    -> 출력이 이미 한계에 걸린 방향으로는 적분하지 않는다 (`control/trot.py`, 조건부 적분).
  - 그래도 처진 자세에서 서서 걷는 명령을 계속 내고 있다가 토크가 돌아오면 다리가 튕겨 몸이 떠서 -73° 돌았다 -> 다리 처짐을 보고 일어서기.
  - 30%에서는 처짐이 띄엄띄엄이라 "한 번이라도 괜찮으면 0"으로는 감지하지 못해 -110° 돌았다 -> 처진 시간을 쌓고 빼는 방식.
  - 정상 보행의 0.5초 지속 처짐은 최대 0.9 cm (평지, 요철, 자국, 지형 인지 포함 5종 측정). 9개 시나리오 × 시드 3개에서 일어서기는
    자국에 걸린 vehicle_crossing 한 번(2회)만 들어갔다.
- 넘어짐 판정: 똑바로 엎드린 자세는 다리 모양에 따라 몸통이 0.08~0.14 m여서 높이로는 넘어짐과 구분되지 않는다. 그래서 넘어짐은
  기울기(1 rad)로 판정하고, 높이 기준은 0.12 m에서 0.04 m(몸통이 땅에 박힘)로 낮췄다. 뒤집히면 기울기로 걸린다.
  기존 시나리오 3종 × 시드 3개(rut_crossing, vehicle_crossing_soft, hmmwv_follow)의 판정과 넘어진 시각은 그대로였다.

`<초>` 자리에 `-`를 쓰면 `clear`까지 유지한다. 시간이 다 되면 시뮬레이션 시각 기준으로 저절로 풀리므로 기록으로 다시 돌려도 같은 스텝에서 풀린다.
RViz 정보판에 `FAULT:이름(남은 초)`가 빨간 글씨로 나온다. 센서를 별도 노드로 돌리는 `--sensor-node`에서는 `lidar_blackout`이 적용되지 않는다.

**실행 제어**: `freeze`(일시정지)와 `end`(종료)는 예약할 수 있고, 적용된 제어 주기를 마친 뒤 멈춘다. 일시정지 동안에도 콘솔 요청과
주기 보고, heartbeat는 계속된다. 일시정지 중에 접수된 명령은 재개해야 적용되므로 콘솔이 `※ 일시정지 중: resume 하면 적용`으로 알린다
(재개는 제어권을 가진 콘솔만 할 수 있다).
시험이 끝나면(`end`, 넘어짐, 시나리오 시간 끝, 시뮬레이터 Ctrl+C) 시뮬레이터가 접속한 콘솔에 알리고, 콘솔은 `시험이 끝났다 (이유, 기록 폴더)`를 띄운 뒤
링크 감시를 멈춘다 (전에는 끝난 시뮬레이터를 통신 두절로 표시했다). 이후 명령은 보내지 않는다. 일시정지·종료는 물리에 영향이 없으므로 `scenario_replay.yaml`에서 빠지고, 콘솔로 종료했으면 그 시각이 `duration`이 된다.

**링크 감시** (DIS_test와 같은 양방향 heartbeat)
- 콘솔 -> 시뮬레이터 `Report_ConsoleHeartbeat` 1 s, 시뮬레이터 -> 콘솔 주기 보고 0.2 s. 상대에게서 온 어떤 PDU든 생존 신호로 본다.
- 시뮬레이터: 접속한 콘솔 모두에게서 5 s 동안 아무것도 오지 않으면 통신 두절. 단절 시 동작 `--dis-comm-lost STOP`(기본)이면
  로봇 이동 명령 0을 이벤트로 넣는다 (`source: dis_comm_lost`, 기록되므로 다시 실행해도 같다). `CONTINUE`면 그대로.
  다시 받으면 OK로 돌아가지만 명령은 자동으로 되돌리지 않는다.
- 콘솔: 시뮬레이터 보고가 3 s 끊기면 "정보 갱신 안 됨", 5 s면 "통신 두절"로 표시한다.

**개체 투입과 흙 상태** (Chrono 시나리오, 예: `scenarios/dis_chrono.yaml`)
- 시나리오의 `chrono.vehicle`에 `t_start: null`을 두면 HMMWV를 시작 때 만들어 출발점에 제동해 두고 **숨긴다**
  (땅속 깊이 둔 포즈로 내보내 화면과 LiDAR에 보이지 않고 근접 판정도 하지 않음). `spawn`이면 나타나 시나리오에 선언한 경로를 따라 출발한다
  (`dis_chrono`: (5, -8) -> (5, 8), 로봇 진행선을 x = 5 m에서 가로지름. 변형 지면은 x 3.5~6.5 m).
  속도만 콘솔에서 정할 수 있다. `despawn`이면 제동하고 다시 숨긴다.
- 실행 중에 새로 만들지 않는 이유: Chrono에서 시뮬레이션을 진행한 뒤 HMMWV를 만들면 SCM 흙에 비정상적으로 깊이 빠졌고
  (차체 높이 0.57 -> 0.36 m), SCM 계산 영역(active domain)을 붙이면 프로세스가 죽었다 (`SCMLoader::UpdateActiveDomain`). 그래서 미리 만든 슬롯을 투입하는 방식이다.
  숨겨 둔 동안에도 차량 무게로 출발점의 흙이 조금 눌린다.
- **로봇 앞으로 지나가게 하기** (`spawn ahead [간격] [속도]`, `cross_ahead`): 차량과 로봇 사이에는 물리 작용이 없어(문서 §5.4)
  시점을 잘못 맞추면 차가 로봇을 뚫고 지나갔다. 시뮬레이터가 로봇의 위치·방향·명령 속도와 차량 경로로 교차점을 구하고,
  차 꼬리가 로봇 진행선의 "로봇 앞 (간격) m 지점"을 로봇보다 0.3초 먼저 지나가는 순간에 출발시킨다
  (차량 이동 시간은 이 PC 측정값: 목표 속도의 95%, 출발 지연 0.15 + 0.08 × 속도 초). 접수 응답에 예상 출발 시각이 오고,
  로봇이 너무 가까우면 `TOO_LATE`, 진행선이 경로와 만나지 않으면 `NO_CROSSING`. 기다리는 동안 로봇이 방향을 바꿔도 다시 판단한다.
  확인: 로봇이 출발 직후 요청 -> 3.0초에 출발, 차 꼬리가 지날 때 로봇은 선보다 2.7 m 앞, 최소 거리 2.96 m.
- **양보** (`vehicle.yield_to_robot: true`, `dis_chrono`에서 켬): 차 앞 진로(앞 9 m, 옆 ±1.8 m, 차체 중심 기준)에 로봇이 있으면 HMMWV가 제동하고
  기다린다. 시점이 어긋난 `spawn`이면 차가 로봇 앞에서 서 있다가 로봇이 건너간 뒤 그 뒤로 지나간다 (확인: 약 10초 대기, 최소 거리 2.89 m).
  로봇 위치는 Chrono 교환 때마다 보내므로(0.04 s) 결정적이다. `vehicle_crossing` 등 기존 시나리오는 꺼져 있어 결과가 같다.
- **로봇 발자국** (`scenarios/dis_footprints.yaml`): `dis_chrono`는 HMMWV 자국만 계산하고 로봇 발자국은 계산하지 않는다
  (5 cm 격자에서는 발이 격자점 사이로 빠지고, 발자국 연결도 꺼져 있음). 발자국에는 2 cm 격자와 Chrono 1 ms 스텝이 필요한데,
  HMMWV까지 같은 조건으로 계산하면 이 PC에서 실시간의 0.06배로 느려졌다. 그래서 HMMWV 없이 발자국만 계산하는 콘솔 시나리오를 따로 두었다
  (실시간의 약 2.6배). 변형 지면은 x 1~9 m. 12초 걷기, 흙별 발자국 깊이 평균/최대:
  hard 0.7 / 1.2 cm, firm 1.9 / 4.9 cm, soft 3.0 / 8.4 cm (같은 시간에 전진 4.1 / 3.6 / 2.8 m: 무를수록 발이 빠져 느려짐).
  mud는 변형 지면에 들어서자마자(x 약 1.25 m) 발이 계속 빠지며 갇힌다 (구덩이 15 cm = 시나리오 지형 높이 하한, 몸통 0.18 m까지 내려앉음, 넘어지지는 않음).
- 흙: `soil hard|firm|soft|mud`. HMMWV 자국 깊이 약 1.8 / 5.5 / 15 cm, mud는 더 무르고 미끄럽다. 이후 생기는 변형부터 적용된다.
  확인: `soil soft` 뒤 투입한 HMMWV가 14.7 cm 자국을 남겼다.
- 투입·흙 명령은 다음 Chrono 교환 구간(0.04 s)부터 적용된다. 교환 시각이 시뮬레이션 시각으로 정해져 있어 기록으로 다시 돌리면
  로봇과 차량 위치가 비트 단위로 같다 (`test_entity_and_soil_with_chrono`). Chrono 없는 시나리오에서 투입은 거부(`NO_CHRONO`),
  흙은 무른 흙(`foot_soil`)도 없을 때만 거부(`NO_SOIL`).
- **무른 흙 시나리오에서 `soil`** (2026-10-17): 로봇 발의 기본 흙(지역 밖)을 바꾼다. 직접 정한 지역 흙(`regions`)은 그대로이고,
  Chrono가 있으면 Chrono 흙도 함께 바뀐다. 다른 이벤트처럼 적용 스텝부터 (디딤 중인 발도 그 스텝부터 새 흙).
  ```bash
  python -m sim.rt_link scenarios/soil_strip.yaml --dis-port 3000 --dis-wait --brain shm --rviz --set 'events=[]'   # 터미널 1 (sim.runner도 된다)
  python -m dis_console.console --sim 127.0.0.1:3000                                            # 터미널 2: cmd 0.4, soil soft, end @20
  ```
  `soil_strip.yaml`에는 1초에 걷기 시작하는 시나리오 이벤트가 있어 그대로 띄우면 콘솔 명령 없이도 걷는다 (`--dis-wait`는 접속할 때까지
  시작만 미룬다). 콘솔로만 조종하려면 `--set 'events=[]'`로 이벤트를 비운다 (콘솔용 `dis_console.yaml`, `dis_chrono.yaml`은 처음부터 비어 있다).
  C++ 코어에는 관리 프로세스가 새 흙의 지지력 표를 계산해 공유 메모리(`soil_update`, 규약 13판)로 그 스텝에 보낸다. 표 계산을 배열로 바꿔
  9.8 -> 0.6 ms로 줄였다 (처음에는 실시간에서 1스텝 늦게 걸려 재실행과 달랐다: 1.141 vs 1.165 m). 지금은 실시간 콘솔로 바꿔도 늦게 걸린 변경 0,
  재실행과 같다 (3번 확인). lockstep에서는 `sim.runner`와 비트 단위로 같다 (`test_foot_soil_matches_runner`, 3초에 진흙으로).
  흙별 MOP(`foot_sink_by_soil`)의 기본 흙 항목은 바뀌기 전후를 합쳐 세고 이름은 마지막 흙이다 (흙 바꾼 시각은 기록의 이벤트에 남는다).
- 이 PC에서 HMMWV가 달리는 동안은 실시간의 약 0.87배로 돈다.

- **좌표**: 시뮬레이터 세계 좌표 (원점 = 로봇 출발점, +x = 처음 바라본 방향, +y = 왼쪽, m). `dis_console` 시나리오의 지형은 ±30 m이고,
  MuJoCo에는 로봇을 따라다니는 ±3 m 창만 올린다.
- **로봇 기준으로 넣기 (`ahead`)**: 콘솔이 마지막 주기 보고(0.2 s 간격)와 명령 속도로 적용 시점의 로봇 위치를 예측해 세계 좌표로 바꿔 보낸다.
  메시지와 기록은 절대 좌표 그대로라 재현성은 같다. 실제 속도가 명령보다 느리면 그만큼 조금 더 앞에 생긴다.
- **적용 위치 확인**: 지형 패치의 Complete 응답에 적용 순간 로봇 기준 위치 `robot_rel` [앞, 왼쪽]이 들어간다.
  콘솔은 `적용 완료 t=… (로봇 기준 앞 1.48 m, 왼쪽 0.02 m)`처럼 보여 주고, 로봇 뒤 0.3 m 넘게 떨어진 곳이면 "로봇이 이미 지나간 곳"이라고 알린다.
- **턱 (`ridge`)**: 따로 메시지를 만들지 않고 깊이가 음수인 완만한(cosine) `rut` 패치로 보낸다. 시드 2개 확인에서 5 cm 턱은
  지형 모름 트롯이 한 번은 넘고 한 번은 넘어졌고, 지형 인지 트롯은 둘 다 넘었다.
- **시각 T 적용** (문서 §10.1): `t_apply`가 있으면 그 시뮬레이션 시각에, 없으면 받은 제어 주기에 적용. 이미 지난 시각은 거부(`T_APPLY_PASSED`).
- **거부**: 접속 전 요청 `NOT_CONNECTED`, 범위 밖·값 누락 `INVALID_VALUE`, 모르는 메시지 `UNSUPPORTED`, 정지 중이 아닌데 재개 `NOT_FROZEN`,
  개체 `ENTITY_ACTIVE` / `ENTITY_NOT_ACTIVE` / `NO_ENTITY_SLOT`. 다른 Exercise ID와 다른 수신자 앞 PDU는 응답 없이 버린다.
- **재현성** (문서 §10.1 "초기 구성과 이벤트 로그가 재실행 가능한 시나리오 스크립트"):
  - 실행 폴더에 `dis_events.jsonl`(받은 요청과 보낸 응답, 벽시계와 시뮬레이션 시각)과
    `scenario_replay.yaml`(적용된 이벤트를 적용 시각으로 넣은 시나리오)이 남는다.
  - `python -m sim.runner runs/<실행>/scenario_replay.yaml`로 콘솔 없이 같은 결과가 나온다. 실시간 실행을 lockstep으로 다시 돌려도
    로봇 궤적이 비트 단위로 같다 (`test_console_events_replay_bit_identical`, 고장 주입 포함). 실제 실행에서도
    링크 두절·일시정지·예약 종료가 들어간 세션의 종료 시각, 전진 거리, 옆 표류가 같았다.
  - 이벤트는 제어 주기 시작에서 적용한다. 같은 프로세스 실행이 결정적이므로, 언제 도착했든 적용 시각만 같으면 결과가 같다.
**제어권** (DIS_test와 같은 방식)
- 명령할 수 있는 콘솔은 하나다. 콘솔은 기본으로 제어권을 요청하고(`role: control`), 이미 다른 콘솔에 있으면 `CONTROL_BUSY`로 거부된다.
  `--observe`로 접속하면 관찰 콘솔이 되어 주기 보고만 받고, 명령하면 `NOT_IN_CONTROL`로 거부된다.
- 콘솔 명령 `release`(내놓기), `take`(받기). 콘솔을 `quit`으로 끝내면 제어권을 내놓는다.
- 제어 콘솔이 통신 두절되면 단절 시 동작을 실행하고 제어권을 푼다. 그 콘솔이 돌아와도 링크만 OK가 되고, 제어권은 `take`로 다시 받아야 한다
  (그 사이 다른 콘솔이 받았을 수 있음). 콘솔은 주기 보고의 `control_owner`로 제어권이 풀린 것을 알린다.

**메시지 인증** (`dis_console/auth.py`, HMAC-SHA256 공유 키)
```bash
python -m dis_console.auth keygen ~/.config/physics_ai_test/dis.key       # 키 만들기 (권한 600, 저장소 밖에 둔다)
python -m sim.runner scenarios/dis_console.yaml --dis-port 3000 --dis-wait --rviz --dis-key ~/.config/physics_ai_test/dis.key
python -m dis_console.console --sim 127.0.0.1:3000 --key ~/.config/physics_ai_test/dis.key
```
- 키가 있으면 모든 PDU 끝에 Variable Datum 하나(카운터 8 B + HMAC 32 B)를 붙이고, 받은 PDU는 확인해서 맞지 않으면 **응답 없이 버린다**
  (공격자에게 단서를 주지 않음). 시뮬레이터 터미널에 `DIS 인증 실패로 버림`이 나오고 원본 기록에 `"dropped": "auth"`로 남는다.
- MAC은 헤더(Exercise ID, PDU 종류, 타임스탬프)와 페이로드를 모두 덮는다. 한 바이트라도 바뀌면 거부된다 (예: DIS_test 재생기가 Exercise ID를 99로 바꾼 명령).
- 재전송 공격: 카운터 = 보낸 시각(마이크로초). 30초 넘게 어긋나면(오래된 캡처) 거부하고, 보낸 쪽별로 카운터가 줄면 거부한다.
  응답이 없어 같은 요청을 그대로 다시 보내는 핸드셰이크 재전송은 최근 받은 패킷과 바이트까지 같으면 받는다 (다시 실행하지 않고 응답만).
  다른 장비끼리 쓰려면 시계를 맞춰야 한다 (NTP/PTP).
- 인증 datum을 모르는 체계(DIS_test, Wireshark)도 Variable Datum이 하나 더 있는 것으로 읽는다.
- 키 없는 콘솔로 접속하면 응답이 없어 콘솔이 "인증을 쓰는 중일 수 있다 (`--key`)"고 알린다.

**받는 주소**: 기본은 이 PC 안(127.0.0.1)에서만 받는다. `--dis-host <주소>`로 다른 장비의 콘솔을 받을 수 있지만, **`--dis-key`가 없으면
실행을 거부한다** (인증 없이 열면 같은 네트워크의 누구나 로봇에 명령할 수 있다). 다른 장비의 콘솔은 `--sim <시뮬레이터 주소>:3000 --key <같은 키>`.
이 기능은 이 PC 안에서만 시험했다.

**원본 PDU 기록** (`dis_pdus.jsonl`, `dis_pdus.pcap`, 문서 §11 원본 층)
- 시뮬레이터가 받고 보낸 PDU를 그대로 남긴다. 형식은 DIS_test 기록 중계기와 같아 그쪽 도구로 바로 읽힌다:
  ```bash
  cd ~/DIS_test
  python3 -m siman_r.player ~/physics_ai_test/runs/<실행>/dis_pdus.jsonl --print --speed 0      # 타임라인
  python3 -m siman_r.player ~/physics_ai_test/runs/<실행>/dis_pdus.pcap --print --vehicle-port 3000
  wireshark ~/physics_ai_test/runs/<실행>/dis_pdus.pcap                                          # UDP 3000 = DIS
  ```
- `dis_events.jsonl`(해석된 요청·결과)과 `scenario_replay.yaml`(적용된 이벤트)은 그대로 남는다. 원본 기록은 무엇이 오갔는지(인증 실패 포함),
  replay 시나리오는 시뮬레이션에 무엇이 적용됐는지를 보여 준다.

**DIS_test 기록 중계기·재생기 연결** (도구는 `~/DIS_test`에 있고 이 저장소에 복사하지 않았다)

```bash
# 터미널 1: 시뮬레이터 (3000)
python -m sim.runner scenarios/dis_console.yaml --dis-port 3000 --dis-wait --rviz --dis-key ~/.config/physics_ai_test/dis.key
# 터미널 2: 기록 중계기 (콘솔 -> 3001 -> 시뮬레이터 3000). Enter로 링크 차단/복구, Ctrl+C로 저장하고 끝
cd ~/DIS_test && python3 -m siman_r.recorder --listen 3001 --vehicle 127.0.0.1:3000 --out recordings/sim_session
# 터미널 3: 콘솔은 중계기로 보낸다
cd ~/physics_ai_test && python -m dis_console.console --sim 127.0.0.1:3001 --key ~/.config/physics_ai_test/dis.key
# 재생 (출력만 / 수신기로 / 시뮬레이터로)
cd ~/DIS_test
python3 -m siman_r.player recordings/sim_session.jsonl --print --speed 0
python3 -m siman_r.monitor --port 4000 &  python3 -m siman_r.player recordings/sim_session.jsonl --target 127.0.0.1:4000
python3 -m siman_r.player recordings/sim_session.jsonl --target 127.0.0.1:3000 --from console
```
- 중계기는 바이트를 바꾸지 않고 전달하므로 인증 서명이 그대로 통과한다. 중계기 기록은 양 끝 사이(콘솔이 실제로 보낸 것)이고,
  시뮬레이터의 `dis_pdus.*`는 시뮬레이터가 실제로 받은 것이라, 둘을 비교하면 망에서 잃은 패킷을 알 수 있다 (문서 §11.2).
- 확인 (2026-10-09): 콘솔 -> 중계기 -> 시뮬레이터로 명령, 중계기에서 링크 8초 차단 -> 시뮬레이터 5초 뒤 통신 두절(로봇 정지, 제어권 해제)
  -> 복구 후 콘솔이 "제어권이 풀렸다" -> `take` -> 명령 -> `end`. 패킷 125개 기록.
- 재생기로 시뮬레이터에 다시 보낸 결과:

| 대상 | 재생 방법 | 결과 |
|---|---|---|
| 인증 쓰는 시뮬레이터 | 기본 (Exercise ID를 99로 바꿈) | 모두 버림 (MAC 불일치. 인증 없이도 Exercise ID가 달라 버려진다) |
| 인증 쓰는 시뮬레이터 | `--keep-exercise` (바이트 그대로) | 모두 버림 (30초 지난 캡처) |
| 인증 없는 시뮬레이터 | `--keep-exercise` | 명령이 다시 실행된다 (접속, 이동 명령, 종료) |

- 원본 PDU 재생은 벽시계 기준으로 보내므로 원래와 다른 시뮬레이션 시각에 적용된다. 똑같이 재현하려면 `scenario_replay.yaml`을 쓴다
  (적용 시각으로 기록되어 비트 단위로 같다). 원본 재생은 연동 시험(다른 체계가 같은 PDU를 받는지, 부하)용이다.
- 한계: 인증을 써도 새로 띄운 시뮬레이터는 30초 이내의 캡처를 처음 보는 카운터로 받아들인다 (같은 시뮬레이터 안에서는 카운터로 막힌다).
  시뮬레이터 `dis_pdus.jsonl`의 방향은 `console->sim` / `sim->console`이라 재생기의 `--from console`은 되고 `--from vehicle`은 맞지 않는다.

**아직 없는 것** (문서 §10.2의 나머지)
- 임의 위치·여러 대 개체 투입 (지금은 시나리오에 선언한 HMMWV 한 대), 표준 Entity State PDU, 임무 명령 (C-BML Order),
  기상(날씨, 시정 -> 센서 영향), 교전 효과, 장애물·지뢰, 전자전 (GNSS 재밍, 통신 열화. 링크 두절은 고장 주입으로 가능)
- 초기 구성 MSDL (지금은 시나리오 YAML)
- 암호화 (인증만 있고 내용은 보인다), 키 교체·여러 키, 다른 장비 사이 시험
- Live 로봇 권한 분리: 실제 로봇에는 이동 명령이 아니라 임무만 보내야 한다 (§10.1). 지금의 `Event_SetCommand`는 가상 모드 전용이다.

## 강화학습 준비 (GPU 장비에서)

**이 PC에서 MJX 학습 실험** (2026-10-17, 실험적): GTX 1650(4 GB)이 있다. NVIDIA 드라이버는 RT 커널에서 올라가지 않으므로(PREEMPT_RT 미지원,
모듈이 일반 커널용으로만 빌드됨) 학습은 일반 커널(`6.8.0-138-generic`, 부팅 메뉴 Advanced options)로 부팅해서 한다.
conda 환경 `mjx` (Python 3.11, JAX 0.8.2 CUDA 12, MuJoCo 3.5.0 + MJX, Brax 0.14.2. JAX 0.10은 Brax 0.14와 맞지 않음).

```bash
JAX_PLATFORMS=cpu ~/miniconda3/envs/mjx/bin/python -m train.train_mjx --smoke        # RT 커널(GPU 없음): 전체 경로 확인 (약 3분)
~/miniconda3/envs/mjx/bin/python -m train.train_mjx --envs 1024 --steps 20000000     # 일반 커널 + GPU
```
- `train/mjx_env.py`: 평지 걷기. actor = 배치용 관측 47개 + 잡음 + 연결 지연 0~2주기 (JAX 관측 함수는 `obs_reference.npz`와 최대 5e-7),
  critic = 참 몸통 속도·높이·발 접촉 추가 (비대칭). 행동은 카드 규칙(기본 자세 + 0.25 × action), 정책 출력 −1~1 × 2. PD kp 40, kd 1.
- `train/train_mjx.py`: Brax PPO -> ONNX(관측 정규화 포함, 저장 전에 Brax 추론과 비교) -> 정책 카드. 그다음 mj_ros에서
  `make_policy_reference.py`, `test_policy.py`, `sim.runner --policy`.
- CPU 확인 (RT 커널): 환경 16개, 2560스텝 학습 180초, ONNX = Brax 최대 차이 0, 시뮬레이터에 탑재되고 `test_policy` 4개 통과
  (학습량이 아주 적어 걷지는 못함). 학습 안 된 정책이 일어서기 복구를 자주 불러 입출력 기준이 어긋나던 것을 고쳤다
  (`make_policy_reference.py`가 복구 중인 스텝을 건너뜀).
- **GPU 확인** (일반 커널, GTX 1650): JAX가 `CudaDevice`를 잡는다. 환경 수별 처리량 (제어 스텝/초, GPU 메모리 최대):
  128: 2,988 (76 MiB), 512: 3,463 (258 MiB), 1,024: 4,145 (514 MiB), 2,048: 4,353 (857 MiB), 4,096: 4,246 (1,674 MiB).
  1천~2천 개에서 약 4,200으로 포화 (CPU 369의 약 11배). 병목은 메모리가 아니라 연산. 첫 스텝 JIT 컴파일 약 25초.
- **첫 학습** (환경 1,024개, 1천만 스텝, 54분, 학습 중 실효 약 2,800 스텝/초): 전체 경로(학습 -> ONNX(Brax와 차이 0) -> 카드 -> 시뮬레이터
  탑재)가 GPU에서도 된다. 하지만 정책은 넘어짐 기준(0.15 m) 바로 위로 웅크리고 서 있기만 배웠다 (몸통 0.155 m, 전진 0.24 m에서 멈춤).
  평가 보상은 113만 스텝에서 12.7로 가장 높았다가 끝에 0.8로 떨어졌다. 학습 환경(MJX)과 Python 시뮬레이터에서의 동작이 거의 같아
  (0.155 / 0.165 m, 0.24 / 0.31 m) 학습한 것이 배치 쪽으로 그대로 옮겨진다는 확인은 됐다. 정책은 저장소에 넣지 않았다 (`policies/go2_mjx_flat`).
  - 원인: 서 있기만 해도 속도 추종 보상을 꽤 받고(명령 0.4 m/s에서 1스텝 약 0.5), 걷다 넘어지면 벌점, 몸통 높이 벌점 없음 -> 흔한 국소 최적.
  - 또 하나: 제어 노드의 다리 처짐 복구(`control/node.py` SAG_M)가 낮은 게인(kp 40)의 학습 정책을 처짐으로 오인해 600스텝 중 557스텝을
    덮어썼다 (규칙 기반 보행기의 높은 게인에 맞춘 기준). 정책이 제대로 서도 생길 문제라 따로 고쳐야 한다.
- **학습 정책을 시뮬레이터에서 보기** (MJX 정책 = 카드만 바꾸면 두 실행기 모두에 탑재):
  ```bash
  python -m sim.runner scenarios/flat_trot.yaml --policy policies/go2_mjx_flat/card.yaml --rviz                 # Python
  python -m sim.rt_link scenarios/flat_trot.yaml --policy policies/go2_mjx_flat/card.yaml --brain shm --rviz    # C++ 코어 (실시간)
  python -m sim.rt_link scenarios/flat_trot.yaml --policy policies/go2_trot_bc_est/card.yaml --brain shm --rviz # 비교: 모방학습 정책 (걸음)
  ```
  `--mjviz`(MuJoCo 화면), `--lockstep`(sim.runner와 같은 결과), `--brain inproc|ros`, `scenarios/rough_rut.yaml`로 바꿀 수 있다.
  MJX 정책은 낮게 웅크리고(몸통 약 0.16 m) 30 cm쯤 움찔한 뒤 서 있고, 대부분의 시간 동안 일어서기 복구가 정책을 덮어쓴다.
  모방학습 정책은 0.4 m/s로 걷다 8초에 왼쪽으로 돈다 (12초에 약 4 m).

  | 실행 (MJX 정책, flat_trot 12초, 일반 커널) | 넘어짐 | 전진 | 비고 |
  |---|---|---|---|
  | `sim.runner` | 아니요 | 0.279 m | CoT 1.366 |
  | `sim.rt_link --lockstep --brain inproc` / `shm` | 아니요 | 0.279 m | CoT 1.366 (sim.runner와 같음) |
  | `sim.rt_link --brain shm` (실시간) | 아니요 | 0.279 m | 늦은 명령 0, 주기 초과 0, SCHED_FIFO 잡힘 (일반 커널이라 실시간 보장은 없음) |
- **다음 판 제안 (하지 않음)**: 몸통 높이 벌점(목표 0.27 m), 넘어짐 기준 0.20 m, 보행 위상에 맞춘 대각 다리 디딤 보상, 더 날카로운 속도 추종,
  3천만 스텝(이 GPU에서 약 2.5~3시간). 제어 노드는 학습 정책 카드면 처짐 복구 기준을 게인에 맞추거나 카드에서 끌 수 있게.


**정리: MJX 강화학습은 무엇을 했고, 모방학습과 무엇이 다른가** (2026-10-17)

알고리즘: **PPO** (Brax 0.14 `ppo.train`), **비대칭 actor-critic**.

| 항목 | 설정 |
|---|---|
| actor (정책) | 입력 = 배치용 관측 47개(잡음 포함). MLP 47-128-128-128-12, silu. 출력 tanh -> × 2 = 카드 단위 action (ONNX에 같은 곱) |
| critic (가치) | 입력 55개 = 잡음 없는 관측 47 + 참 몸통 속도(몸통 좌표) 3 + 몸통 높이 1 + 발 접촉 4. MLP 256-256-256 |
| PPO | 환경 1,024개, unroll 20, 배치 256 × 미니배치 4, 배치당 갱신 4회, 학습률 3e-4, 엔트로피 1e-2, 할인 0.97, clip 0.2, 기울기 노름 1, 관측 정규화 |
| 환경 | 평지, 에피소드 20 s, 명령 10 s마다: vx U[-0.2, 0.8], 회전 U[-0.6, 0.6] rad/s, 10 %는 정지. 명령 가속 제한 0.5, 보행 위상(주기 0.36 s), 관측 잡음, 연결 지연 0~2주기, 시작 관절 ±0.1 rad |
| 행동·PD | 카드 규칙: 기본 자세 + 0.25 × action, PD kp 40, kd 1 (물리 스텝마다), 토크 한계는 명세 |

보상 (제어 스텝마다, 합에 dt=0.02를 곱함):

| 항 | 식 | 가중치 |
|---|---|---|
| 전진·옆 속도 추종 | exp(-‖v_cmd,xy - v_xy‖² / 0.25) (몸통 좌표) | +1.0 |
| 회전 속도 추종 | exp(-(ω_cmd - ω_z)² / 0.25) | +0.5 |
| 위아래 속도 | v_z² | -2.0 |
| 몸통 흔들림 | ‖ω_xy‖² | -0.05 |
| 자세 (기울기) | ‖중력 벡터의 xy 성분‖² | -2.0 |
| 토크 | ‖τ‖² | -2e-4 |
| 행동 변화 | ‖a_t - a_t-1‖² | -0.01 |
| 발 공중 시간 | Σ (공중 시간 - 0.12 s) × 이번에 닿은 발 (걷기 명령일 때만) | +0.5 |
| 정지 자세 | ‖q - 기본 자세‖² (정지 명령일 때만) | -0.5 |
| 넘어짐 | 몸통 < 0.15 m 또는 기울기 60° 초과면 그 스텝 보상 = -2, 에피소드 끝 | |

결과와 원인: 1천만 스텝(54분)에서 정책은 넘어짐 기준 바로 위(0.155 m)로 웅크리고 서 있기만 배웠다.
- 서 있기만 해도 속도 추종 보상을 꽤 받는다 (명령 0.4 m/s에서 exp(-0.16/0.25) = 0.53, 회전 0.5와 합치면 1스텝 약 1.0).
- 걸으려다 넘어지면 큰 벌점을 받고, 몸통 높이 벌점은 없다. 그래서 낮게 웅크리면 넘어질 위험이 줄어든다 -> 흔한 국소 최적.
- 발 공중 시간 보상은 발을 들어야만 받는데, 처음 탐색에서 발을 들면 넘어지기 쉬워 이 보상을 거의 보지 못했다.
- 학습량도 적다. 이런 정책은 보통 수천만~수억 스텝을 학습한다 (큰 GPU에서 수십 분, 이 GPU에서 수 시간~하루).

개선 방향 (아직 하지 않음, 효과가 클 것으로 보는 순서):

| 개선 | 내용 | 기대 |
|---|---|---|
| 모방학습 정책으로 시작 | actor를 `go2_trot_bc_est`(관측이 같다)로 초기화하거나, 처음 얼마 동안 모방 손실(규칙 기반 트롯의 행동과의 차이)을 더한 뒤 PPO로 다듬는다 | 이미 걷는 상태에서 출발해 "웅크리고 서기"로 빠지지 않는다. 신경망 모양(지금 ELU 128-128, 출력 tanh 없음)을 맞춰야 한다 |
| 몸통 높이 벌점 | (z - 0.27)², 가중치 수십 | 웅크리기를 막는다 |
| 넘어짐 기준 | 0.15 -> 0.20 m | 웅크린 자세를 넘어짐으로 |
| 보행 위상 보상 | 정책이 받는 보행 위상에 맞춰 대각 다리(FL+RR / FR+RL)가 번갈아 디디면 보상, 발 들어 올리기(발 높이) 보상 | 발을 떼는 탐색을 유도 |
| 속도 추종을 날카롭게 | 오차 폭 0.25 -> 0.1 정도, 또는 정지 명령 비율을 줄임 | 서 있기로 얻는 점수를 줄인다 |
| 교육과정 | 처음엔 느린 명령, 잘 따라가면 빠르게. 평지 -> 요철 -> 홈 | 학습이 안정 |
| 무작위화 | 마찰, 질량, 밀기(외란), PD 게인 | 시뮬레이터 차이·실기에 강해짐 |
| 보상 항별 기록 | 항마다 평균을 로그로 | 어느 항이 학습을 끌고 가는지 진단 |
| 학습량 | 3천만~1억 스텝 (이 GPU에서 약 3~10시간) | |
| 제어 노드 | 다리 처짐 복구 기준을 카드의 PD 게인에 맞추거나 카드에서 끔 | 낮은 게인 정책을 오인해 덮어쓰지 않게 |

모방학습(`go2_trot_bc_est`, `train/imitate_trot.py`)은 어떻게 했나:
- **전문가**: 규칙 기반 트롯 보행기 (`control/trot.py`). **학생**: MLP 47-128-128-12 ELU, 관측 정규화를 ONNX에 넣음. numpy로 직접 학습(Adam, 평균제곱오차), PyTorch 없이 CPU.
- **DAgger 6회**: 처음에는 전문가가 로봇을 움직이고(β = 1), 회차마다 학생이 직접 움직이는 비율을 늘린다 (β = 1, 0.5, 0.25, 0.1, 0, 0).
  학생이 움직인 상태에서도 전문가의 정답 행동을 받아 데이터에 더한다. 전문가 상태만 배우면 작은 오차가 쌓여 못 본 상태로 흘러가 넘어지기 때문이다.
- **무작위 시나리오**: 요철(60 %), 범프, 상자형 홈, 2~4초마다 바뀌는 명령(정지 포함), 연결 지연 0~2주기. 관측은 로봇 경계의 추정값
  (센서 잡음 + 상태 추정기) 그대로. 5개 프로세스로 모아 113,895개 표본, CPU 323초.
- 결과: flat_trot 4.24 m, rough_rut 4.04 m, 넘어짐 없음.

모방학습의 여러 방식과 DAgger를 고른 이유:

| 방식 | 내용 | 특징 |
|---|---|---|
| 행동 복제 (Behavior Cloning, BC) | 전문가 시연(상태 -> 행동)을 모아 지도 학습 | 가장 기본. 학생이 작은 실수로 전문가가 안 가 본 상태에 들어가면 오차가 쌓여 무너진다 (공변량 이동) |
| DAgger (Ross 2011) | BC + 학생이 직접 움직인 상태에서 전문가에게 정답을 다시 물어 데이터에 더함 | 공변량 이동을 해결. 어떤 상태에서도 정답을 물어볼 수 있는 전문가가 필요하다 |
| 역강화학습 (IRL) | 시연에서 보상 함수를 추정한 뒤 강화학습 | 전문가의 의도까지 배운다. 계산이 무겁다 |
| 적대적 모방 (GAIL, AMP) | 판별기가 "전문가 같은 움직임인지"를 보상으로 줌 | 4족 보행에서는 AMP(Adversarial Motion Priors)로 걸음 모양을 동물처럼 만드는 데 많이 쓴다 |
| 교사-학생 증류 | 특권 정보를 아는 교사 정책(보통 강화학습)을 센서만 보는 학생이 따라 배움 | 4족 보행 연구에서 아주 흔하다. 학생 학습에 DAgger를 많이 쓴다 |

- 여기서는 전문가가 규칙 기반 트롯 보행기(코드)라서 학생이 어디로 가든 그 자리에서 정답을 바로 계산해 줄 수 있다. 그래서 DAgger를 썼다.
  사람 시연이나 녹화 데이터라면 이렇게 물어볼 수 없어 BC나 적대적 방식을 쓴다.
- 위 "학습 방침"의 "필요하면 강화학습 교사 -> 학생 증류"가 교사-학생 방식이다 (`imitate_trot.py`의 DAgger에서 전문가를 신경망 교사로 바꾸면 된다).

| | 모방학습 `go2_trot_bc_est` | MJX 강화학습 `go2_mjx_flat` |
|---|---|---|
| 방법 | DAgger (전문가 행동을 지도 학습) | PPO (보상 최대화) |
| 전문가 필요 | 예 (규칙 기반 트롯) | 아니요 (보상만) |
| 학습 신호 | 매 스텝 "정답 행동" (촘촘하고 직접적) | 보상 (간접적, 탐색 필요) |
| 데이터·시간 | 11만 표본, CPU 5분 | 1천만 스텝, GPU 54분 |
| 관측 | 배치와 같은 추정값 + 지연 | 참값 + 잡음 + 지연 (critic은 특권 정보) |
| 신경망 | 47-128-128-12 ELU | 47-128-128-128-12 silu, tanh × 2 |
| PD | kp 100/150, kd 4 (명세) | kp 40, kd 1 |
| 결과 (flat_trot 12초) | 4.24 m 걸음 | 0.28 m, 웅크리고 섬 |
| 한계 | 전문가를 넘어설 수 없다. 지형 인지 버전은 높이 입력을 무시해 실패 (`go2_trot_bc_terrain`) | 원리상 전문가를 넘어설 수 있지만 보상 설계와 계산량이 필요하다 |

모방학습이 쉽게 된 이유는 매 스텝 정답이 주어지기 때문이다. 강화학습은 보상을 보고 스스로 찾아야 해서 국소 최적에 빠지기 쉽다.
그래서 개선 방향의 첫째로 "모방학습 정책으로 시작"을 꼽았다. 이미 걷는 정책에서 출발해, 강화학습으로 전문가가 못 하는 것(예: 지형 판단)을 더하는 순서다.
이 PC(GPU 없음)에서는 처리량이 나오지 않아 학습은 다른 장비에서 한다. 이 저장소는 **학습 결과(ONNX + 카드)를 받아 시험하는 쪽**이다.
학습 쪽이 맞춰야 할 것과 이미 준비된 것:

| 항목 | 상태 |
|---|---|
| 모델 | `go2_mjx.xml` + 명세 오버라이드 (위 "MJX 준비 사항", `test_specs.py`) |
| 관측 | 지형 모름: `observation` 47개 / 지형 인지: `observation_perceptive` 256개. JAX 관측 함수는 `obs_reference.npz`와 1e-5 안에서 같아야 한다 |
| 행동, PD, 제어 주기 | `action` 절 (기본 자세 + 0.25 × 행동, kp/kd, 20 ms) |
| 배치 조건 | 관측은 추정값(센서 잡음 + 다리 주행거리계), 연결 지연 1주기. 학습 때 잡음과 지연 0~2주기를 무작위로 주기를 권장 (`go2_trot_bc`와 `go2_trot_bc_est`가 이 차이로 크게 갈렸다) |
| 지형 | 무작위 상자형 자국(`train/imitate_trot.py`의 `random_ruts`: 3~6개, 깊이 3~6 cm, 폭 18~35 cm) + 요철. 시험은 rut_crossing, vehicle_crossing |
| 탑재 | 카드 작성 -> `test_policy.py`, `compare_variants.py --policy`, `sim.sweep --param seed`, `test_ros_equivalence.py` |

지형 인지 정책은 학습 때 `height_scan`을 참 지형에서 뽑되, 배치 때 LiDAR 지도의 오차(위치 표류로 생기는 수 cm의 일정한 차이, 앞쪽만 보임)를
흉내 내도록 높이 잡음, 일정한 치우침, 일부 칸 모름(0)을 넣는 것이 좋다.

**학습 방침: 배치용 관측으로 바로 강화학습, critic에만 특권 정보 (asymmetric actor-critic)**
- 행동을 내는 정책(actor)은 처음부터 배치 때와 같은 입력만 받는다: `observation_perceptive`(추정값 + 잡음 섞은 `height_scan`).
  학습 결과를 그대로 ONNX + 카드로 가져와 쓴다. 강화학습 교사를 따로 만들어 모방학습으로 옮기는 두 단계는 거치지 않는다.
- 점수를 매기는 쪽(critic)은 학습 중에만 쓰므로 특권 정보(참 지형 높이, 참 속도, 발 접촉, 지면 마찰)를 받아도 된다. 학습이 쉬워진다.
- 두 단계(교사 -> 학생 증류)가 필요한 경우: 잡음 많은 입력만으로는 학습이 안 될 때, 큰 정책을 작게 줄일 때, 입력 센서를 바꿀 때
  (예: LiDAR -> 카메라). 그때는 `train/imitate_trot.py`의 DAgger를 신경망 교사로 바꿔 쓴다.
- 룰 기반 교사 모방(`go2_trot_bc_*`)은 지형 판단 없는 기본 보행을 CPU로 빠르게 만들어 배치 경로를 시험하는 용도로 남긴다
  (룰 기반 교사를 넘어설 수 없고, 미세한 문턱값 판단은 따라 하기도 어려웠다: 위 `go2_trot_bc_terrain`).

## 실시간 코어 (C++, 문서 §11)

```bash
python -m sim.rt_link --build                                  # 코어 빌드 (cmake, mj_ros의 libmujoco 사용)
python -m sim.rt_link scenarios/flat_trot.yaml                 # 실시간: SCHED_FIFO 80, CPU 5 고정, 메모리 잠금
python -m sim.rt_link scenarios/flat_trot.yaml --lockstep      # 한 스텝씩 (Python 실행과 비교)
python -m sim.rt_link scenarios/flat_trot.yaml --brain shm     # 두뇌를 같은 PC의 별도 프로세스로 (공유 메모리)
python -m sim.rt_link scenarios/flat_trot.yaml --brain ros     # 두뇌를 ROS2 노드로 (같은 PC 또는 다른 PC)
python -m sim.rt_link scenarios/flat_trot.yaml --rviz          # RViz로 보기 (--mjviz: MuJoCo 렌더러). 두뇌 옵션과 함께 쓸 수 있다
python -m sim.rt_link scenarios/rough_rut.yaml --rviz          # 지형이 바뀌는 시나리오 (자국 이벤트, 지형 창)
python -m sim.rt_link scenarios/flat_trot.yaml --variant mjx   # 모델 설정 (sim.runner --variant와 같다)
python -m sim.rt_link scenarios/dis_console.yaml --dis-port 3000 --dis-wait --brain shm --rviz   # DIS 콘솔 (콘솔은 그대로)
python -m sim.rt_link scenarios/rut_crossing.yaml --brain shm --rviz --set controller.perception.sensor=front_lidar   # LiDAR 지형 인지 보행
python -m sim.rt_link scenarios/footprints.yaml --rviz         # Chrono (HMMWV, 변형 지면, 발자국). --lockstep이면 sim.runner와 같은 결과
python -m sim.rt_link scenarios/dis_chrono.yaml --dis-port 3000 --dis-wait --brain shm --rviz   # DIS 콘솔 + Chrono (spawn, soil)
python conformance/test_rt_core.py                             # 규약 일치, 물리 비트 동일, 닫힌 고리 동일, 두뇌 연결 방식·고장, 실시간
```

**빌드: `python -m sim.rt_link --build`가 하는 일** (2026-12-13 정리). cmake 호출이 `sim/rt_link.py`의 `build()`에 그대로 적혀 있다:

```python
def build():
    mj_dir = os.path.dirname(mujoco.__file__)          # mj_ros 환경의 mujoco pip 패키지 폴더
    subprocess.run(["cmake", "-S", "rt", "-B", "build/rt", f"-DMUJOCO_DIR={mj_dir}"], ...)   # 1. 설정
    subprocess.run(["cmake", "--build", "build/rt"], ...)                                       # 2. 컴파일
```

1. 설정 (`cmake -S rt -B build/rt`): `rt/CMakeLists.txt`를 읽어 `build/rt/`에 빌드 파일 (Makefile)을 만든다. `MUJOCO_DIR`로 Python이 쓰는
   바로 그 MuJoCo 패키지 폴더를 넘긴다.
2. 컴파일 (`cmake --build build/rt`): `rt/rt_core.cpp` -> 실행 파일 `build/rt/rt_core`. 이후에는 바뀐 파일만 다시 컴파일한다.

직접 하려면 (같은 일, MuJoCo 경로만 손으로):
```bash
cmake -S rt -B build/rt -DMUJOCO_DIR=$(python -c "import mujoco, os; print(os.path.dirname(mujoco.__file__))")
cmake --build build/rt
./build/rt/rt_core --layout | head -5     # 확인: 공유 메모리 배치 JSON이 나오면 됨
```

`rt/CMakeLists.txt`가 정하는 것:

| 줄 | 뜻 |
|---|---|
| `add_executable(rt_core rt_core.cpp)` | 실행 파일 `rt_core`를 이 파일 하나로 |
| `target_include_directories(... ${MUJOCO_DIR}/include)` | MuJoCo 헤더 (`mujoco.h`)를 pip 패키지 안에서 |
| `file(GLOB MUJOCO_LIB "${MUJOCO_DIR}/libmujoco.so.*")` + `target_link_libraries(...)` | pip 패키지의 `libmujoco.so`에 링크. 실시간 공유 메모리 (`rt`), 스레드 (`pthread`)도 |
| `BUILD_RPATH "${MUJOCO_DIR}"` | 실행할 때 그 폴더에서 libmujoco를 찾도록 경로를 박아 둔다 (환경변수 불필요) |
| `-O2 -ffp-contract=off` | 최적화는 하되 곱셈·덧셈을 한 번에 하는 FMA 합치기는 금지 |
| `CMAKE_BUILD_TYPE Release` | 기본은 최적화 빌드 |

- **왜 pip 패키지의 MuJoCo인가**: Python 러너와 C++ 코어가 같은 MuJoCo 라이브러리 파일을 써야 같은 입력에 같은 물리가 나온다 (버전이나 빌드가
  다르면 미세하게 달라진다). `-ffp-contract=off`도 같은 이유다: numpy는 `a*b + c`를 두 번에 나눠 계산하는데 컴파일러가 FMA로 합치면 반올림이
  달라진다. 이 둘 덕분에 `--lockstep`이 `sim.runner`와 비트 단위로 같다.
- **필요한 것**: 시스템 `cmake`와 C++ 컴파일러 (g++), mj_ros 환경을 켠 상태 (맞는 MuJoCo를 찾도록).
- **다시 빌드할 때**: C++ 코드 (`rt/rt_core.cpp`, `rt/shm_layout.h`)가 바뀌었을 때 (`git pull` 뒤 포함). 안 하면 시작할 때
  "공유 메모리 규약이 다르다 (version ...)" 오류가 난다 (`rt/shm.py`와 코어의 규약 판이 맞아야 한다. 지금 16).

**실행기 고르기: `sim.runner`, `sim.rt_link`, `sim.rt_link --lockstep`**. 시나리오와 `--set` 옵션은 둘 다 같다.

| | `python -m sim.runner` | `python -m sim.rt_link` (기본) | `python -m sim.rt_link --lockstep` |
|---|---|---|---|
| 물리·흙 계산 | Python 프로세스 안 | C++ 코어 (별도 실행 파일) | C++ 코어 |
| 시간 | 비실시간 (lockstep) | **실시간**: 벽시계로 20 ms마다, 누가 늦어도 기다리지 않음 | 비실시간: 코어가 매 스텝 관리 프로세스와 두뇌를 기다림 |
| 두뇌가 늦으면 | 기다림 | 지난 명령으로 진행 (실제로 늦음) | 기다림 |
| 12초 시나리오 | 화면 없으면 몇 초 | 12초 | 화면 없으면 몇 초 |
| 결과 | 기준, 항상 같음 | 타이밍에 따라 조금 다를 수 있음 | 항상 같음, `sim.runner`와 비트 단위로 같음 |
| 통계적 지연 (`control_link`) | 됨 | 안 됨 (실제 지연) | 안 됨 |
| 무른 흙 (`foot_soil`), Chrono, LiDAR, DIS | 됨 | 됨 | 됨 (DIS 콘솔은 실시간 전용) |

- `--rviz`(또는 `--mjviz`)를 붙이면 lockstep도 벽시계보다 앞서지 않게 기다리며 돌아 실시간처럼 보인다. 계산은 그대로 한 스텝씩이라
  결과는 화면 없이 돌린 것과 같다 (`sim.runner --rviz`도 같다). 계산이 실시간보다 느리면(Chrono 등) 화면이 느리게 흐른다.
- C++ 코어에 lockstep이 있는 이유: 타이밍 차이를 없앤 상태에서 Python과 같은 물리를 계산하는지 확인하려고. lockstep 기록이 비트 단위로
  같으면 계산은 맞고, 실시간에서 달라지는 것은 순전히 타이밍 탓이라고 말할 수 있다 (무른 흙을 C++로 옮긴 뒤에도 이렇게 확인).
- 쓰는 곳: 대량 시험·결과 비교·재현은 `sim.runner`(또는 `sim.rt_link --lockstep`), 실제 시간 동작·DIS 콘솔 시험은 `sim.rt_link`.

**몸과 두뇌 조합 한눈에** (2026-12-27 정리). 몸 = 물리 (로봇 동역학·흙), 두뇌 = 보행 알고리즘 (`control/node.py` ControllerNode).

| 실행 | 몸 (물리) | 두뇌 | 주고받는 길 |
|---|---|---|---|
| `sim.runner` | Python | 같은 프로세스 | 함수 호출 |
| `sim.runner --controller-node` | Python | 별도 ROS2 노드 (`control/ros_node.py`) | ROS2 토픽 |
| `sim.rt_link --brain inproc` (기본) | C++ 실시간 코어 | 관리 프로세스 안 | 함수 호출 (관리 프로세스가 공유 메모리로 코어와) |
| `sim.rt_link --brain shm` | C++ 실시간 코어 | 별도 프로세스 (`control/rt_brain.py`) | 공유 메모리 |
| `sim.rt_link --brain ros` | C++ 실시간 코어 | 별도 ROS2 노드 (`control/ros_node.py`, 다른 PC면 `--remote-brain`) | ROS2 토픽 (관리 프로세스가 공유 메모리 <-> 토픽 중계) |

- **`--controller-node`가 하는 일**: `sim.runner`에서 보행 알고리즘을 별도 ROS2 노드로 띄운다 (`--ros2`, `--realtime`이 저절로 켜짐).
  시뮬레이터와는 토픽으로만 주고받는다: 로봇 -> 두뇌 `/robot/low_state` (관절, IMU, 발 힘), 두뇌 -> 로봇 `/robot/low_cmd` (관절 명령),
  운용자 -> 두뇌 `/cmd_vel_stamped` (시나리오 이벤트, 시각을 붙임), `/cmd_vel` (원격 조종). 실제 로봇에 소프트웨어를 올린 것과 같은 형태다.
  예: `python -m sim.runner scenarios/flat_trot.yaml --controller-node --rviz`. 자세한 것은 앞의 "별도 노드 (`--controller-node`)".
- `--controller-node`와 `--brain ros`는 두뇌가 같은 ROS2 노드이고 몸만 다르다 (Python / C++ 코어).
- 두뇌가 늦을 때: `sim.runner --controller-node`는 한 주기 (20 ms)까지 기다리고 늦으면 직전 명령으로 진행 (멈추지 않지만 결과가 흔들릴 수 있다),
  `sim.rt_link --lockstep`은 답이 올 때까지 기다리고 ROS 두뇌면 2초마다 같은 상태를 다시 보낸다 (아래 "lockstep ROS 두뇌가 가끔 첫 상태에서
  멈추던 것"), `sim.rt_link` 실시간은 기다리지 않는다.
- 쓰는 곳: 학습·대량 시험은 같은 프로세스 (빠르고 결정적), 최종 판정 MOP는 별도 노드 (실제 배치와 같은 연결)로 남긴다.

**`sim.rt_link`의 역할: C++ 코어 경로의 관리자(오케스트레이터)**. 물리엔진(C++ 코어, Chrono), 센서, 두뇌를 띄우고 시각과 데이터를 맞춘다.
로봇 물리는 직접 계산하지 않는다. 렌더러와는 중립 스트림으로 느슨하게 이어진다.

```
                         sim.rt_link (관리 프로세스, Python)
        ┌──────────────┬──────────────┼──────────────┬───────────────┐
        ▼              ▼              ▼              ▼               ▼
   C++ 코어       Chrono 서버     LiDAR 작업      두뇌            DIS 서버
 (MuJoCo 물리,   (HMMWV, SCM 흙,  프로세스 2개   (inproc / shm /  (콘솔 요청 접수)
  PD, 센서 모델,  별도 프로세스)                  ros 노드)
  무른 흙)
        │ 공유 메모리      │ 소켓            │ 파이프        │ 공유 메모리·ROS2
        └──────────── 참값 ──────────────▶ 관리 프로세스 ──▶ ROS2 중립 스트림 ──▶ RViz / MuJoCo 화면 어댑터
```

| 역할 | 누가 하나 | `rt_link`가 하는 일 |
|---|---|---|
| 로봇 물리 (MuJoCo), PD 모터, 센서 모델, 무른 흙 | C++ 코어 | 띄우고, 모델·설정·잡음·지형을 공유 메모리로 넘김 |
| 두 번째 물리엔진 (Chrono: HMMWV, 흙 자국) | Chrono 서버 프로세스 | 띄우고, 시각을 맞춰 결과를 주고받음. 실시간에서 많이 뒤처지면 코어를 잠깐 멈춤 |
| LiDAR 계산 | 센서 작업 프로세스 | 스캔 차례를 정하고 결과를 두뇌에 전달 |
| 두뇌 (상위 제어기) | inproc이면 rt_link 안, shm·ros면 별도 프로세스 | 띄우고 연결 (ros면 공유 메모리 <-> ROS2 중계) |
| 시간 진행 | 실시간: 코어가 벽시계로 / lockstep: rt_link가 한 스텝씩 허락 | lockstep에서만 시계를 쥠 |
| 이벤트, 지형 변경, 고장, DIS 콘솔 | rt_link | 직접 함 (Terrain Map Service, 고장 값, 이벤트 적용 시각 기록) |
| 판정·기록 (넘어짐, MOP, timeseries) | rt_link | 직접 함 (코어의 참값으로) |
| 화면 | RViz / MuJoCo 어댑터 (별도 프로세스) | 중립 스트림(ROS2 토픽)을 발행할 뿐, 렌더러를 직접 조종하지 않음. 화면이 몇 개든, 다른 PC든 상관없음 |

`sim.runner`도 같은 관리 역할을 하지만 로봇 물리까지 자기 프로세스 안에서 직접 계산한다.

**관리(오케스트레이션) 때문에 실시간성이 깨지지 않나**: lockstep과 실시간은 실행할 때 고르는 다른 모드라 섞이지 않는다
(`--lockstep`이면 처음부터 끝까지 비실시간, 없으면 끝까지 실시간). 실시간 모드에서 코어는 관리 프로세스를 기다리지 않는다.

| 장치 | 내용 |
|---|---|
| 코어 혼자 시계를 쥠 | 20 ms마다 절대 시각까지 잠들었다 깨어난다 (`clock_nanosleep`). 관리 프로세스·두뇌의 응답을 기다리는 코드가 실시간 경로에 없다 |
| 실시간 우선순위·격리 | SCHED_FIFO 80, CPU 5 고정, 메모리 잠금(`mlockall`), 루프 안 할당 없음 (무른 흙 구멍 지도도 미리 잡음) |
| 공유 메모리로만 주고받음 | 코어는 마지막으로 다 쓴 명령·지형·고장 값을 읽기만 한다. 쓰는 중이면 기다리지 않고 지난 값을 쓴다 |
| 참값·잡음 링 | 코어는 참값을 링에 쓰고 지나간다. 관리 프로세스가 늦으면 따라잡을 뿐 코어를 막지 않는다 |

늦음은 결과에 드러나고 잰다:

| 늦는 쪽 | 코어의 동작 | 보이는 곳 |
|---|---|---|
| 두뇌 | 지난 명령으로 진행 (실제 로봇과 같음) | `cmd_late_steps`, `cmd_latency_ms_*` |
| 관리 프로세스 (이벤트, 지형, 고장) | 다음 스텝 이후에 반영 | `late_applies` (경고도 출력) |
| 관리 프로세스 (센서 잡음 미리 채우기) | 잡음 0으로 대신 | `noise_underruns` |
| 코어 자신의 계산 | 주기를 넘김 | `overruns`, `compute_us_*` |

예외로 실시간 코어를 일부러 멈추는 경우가 둘 있다: (1) Chrono가 0.2 s 넘게 뒤처질 때(`--chrono-max-lag`, 차가 로봇을 뚫고 지나가지 않게.
`chrono_holds`, `chrono_hold_s`. 이 PC에서는 Chrono가 실시간보다 느려 자주 일어난다), (2) DIS 콘솔의 일시정지. 둘 다 정해 둔 규칙대로
멈추고, 그 시간은 실시간 지연으로 세지 않는다 (코어가 다시 시계를 맞춘다). `--rviz`일 때 벽시계에 맞춰 기다리는 것은 lockstep 모드에만
해당하고, 실시간 모드에서는 화면이 코어 속도에 영향을 주지 않는다.

**상위 제어기(두뇌)와 하위 제어기(몸)의 연결** (2026-10-09 결정: 같은 PC와 다른 PC 모두 지원)
```
[하위 제어기 PC]                                                         [상위 제어기 PC]
 C++ 코어 (PD 모터 + 물리 + 센서) ─공유 메모리─┬─ inproc: sim.rt_link 안의 두뇌 (함수 호출)
                                                ├─ shm:    같은 PC의 별도 프로세스 control/rt_brain.py
                                                └─ ros:    sim.rt_link가 중계 ──ROS2──▶ control/ros_node.py (같은 PC 또는 다른 PC)
```
- 코어는 어느 방식이든 공유 메모리만 본다. 네트워크 입출력은 실시간 루프 밖(관리 프로세스)에서 하므로 네트워크가 늦거나 끊겨도
  코어의 20 ms 주기는 흔들리지 않고, "마지막 명령 유지 + 명령 지연 MOP"로 드러난다.
- 두뇌 코드(`control/node.py`의 `ControllerNode`)는 세 방식이 같다. 운용자 이동 명령은 적용 시각을 붙여 미리 보낸다
  (shm: 공유 메모리 명령 링, ros: `/cmd_vel_stamped`). 고장(배터리, IMU, 링크 두절)은 코어가 처리한다.
- 명령에 "어느 시각의 상태로 계산했는지"(시뮬레이션 시각)가 실려 있어, 두 PC의 시계를 맞추지 않아도 지연을 잰다.
- 다른 PC: `python -m sim.rt_link <시나리오> --brain ros --remote-brain`으로 띄우면 노드를 기다린다. 두뇌 PC에서 같은
  `ROS_DOMAIN_ID`로 `python -m control.ros_node` (어느 쪽을 먼저 띄워도 된다). (이 PC 안에서만 시험했다)
  시나리오 파일은 보내지 않아도 된다: 시뮬레이터가 `--set`까지 반영한 controller 절, 정책 카드(저장소 기준 경로), 로봇 메시지 형식을
  `/robot/brain_config`(std_msgs/String JSON, 늦게 붙어도 받는 토픽)로 내고, `--scenario` 없는 노드는 이걸 받아 같은 설정으로 뜬다.
  화면에 렌더러(`--rviz`, `--mjviz`, `--godot`)가 켜져 있으면 그것도 알려, 두뇌가 지형 인지 상태(`/control/terrain_map`,
  `/control/footholds`, 화면용이고 로봇 동작과 무관)를 알아서 발행한다. 두뇌 쪽에서 정하려면 `--publish-perception` / `--no-publish-perception`
  (예전 이름 `--viz`도 받는다).
  정책 카드와 ONNX는 두뇌 PC의 저장소에도 있어야 한다. `--scenario`/`--policy`/`--ros-msg`를 주면 그 값이 우선한다.
  확인 (같은 PC, 두뇌를 먼저 띄움): rough_rut + 지형 인지(`--set controller.perception.sensor=front_lidar`)가 노드에 그대로 전달됐고,
  flat_trot + `--policy policies/go2_trot_bc/card.yaml`이 ONNX 정책으로 떴다. 렌더러를 켜면 두뇌가 "렌더러 켬"을 받아 지형 지도를 발행하고
  (Godot 중계기가 `/control/terrain_map`을 구독), 끄면 그 토픽이 생기지 않았다. `test_ros_equivalence` 4개 통과.
  같은 PC에서 두 PC처럼 띄우기 (두 터미널 모두 `export ROS_DOMAIN_ID=77`처럼 같은 번호):
  ```bash
  python -m control.ros_node                                                    # 터미널 2 (두뇌), 먼저 띄워도 됨
  python -m sim.rt_link scenarios/rough_rut.yaml --brain ros --remote-brain --godot-lidar --set controller.perception.sensor=front_lidar   # 터미널 1
  ```
  두뇌 노드는 실행 한 번에 설정을 한 번 받는다 (시뮬레이션을 다시 돌리면 두뇌도 다시 띄운다).
  **실시간 결과가 실행마다 크게 다르다** (rough_rut + 지형 인지, ROS 두뇌 실시간 15초): 같은 조건에서 전진 2.2, 3.5, 4.4 m
  (다른 실행 4.05, 4.21, 4.15, 1.91 m). 두뇌의 화면용 발행 여부와는 관계없었다 (켬 2.2, 4.4 m / 끔 3.5 m).
  같은 프로세스 실행은 1.9~2.3 m였다 (`sim.runner` 1.888 m, `sim.rt_link --brain shm` 2.293 m, 각 한 번).
  lockstep에서는 ROS 두뇌도 같은 프로세스와 비트 단위로 같다 (`test_perceptive_trot_ros_node_matches_in_process`).
  원인은 아직 조사하지 않았다 (LiDAR 스캔과 명령이 네트워크로 오가는 시점이 매번 달라서일 수 있다. 늦은 주기 2~34개, 스캔 버림 4~6개).
- lockstep: 세 방식이 Python 시뮬레이터와 비트 단위로 같다. 링크 두절(감쇠·유지), 배터리 저하가 섞여도 같다 (복구 뒤 일어서기 포함).
  링크 두절이 풀린 직후에는 두절 전에 계산된 명령을 실행하지 않고 직전에 실행한 명령을 유지한다 (Python과 같게 맞춤).
- 실시간 15초 (750주기): 명령 지연 평균/최대, 한 주기보다 늦게 실행된 주기 수

| 두뇌 | 지연 평균 / 최대 | 늦은 주기 |
|---|---|---|
| inproc (관리 작업과 한 프로세스) | 20.0 / 40 ms | 1 |
| shm (별도 프로세스) | 20.0 / 20 ms | 0 |
| ros (ROS2, 이 측정 때는 JSON 메시지) | 20.1 / 60 ms | 2 |

- 로봇 경계 메시지는 커스텀 ROS2 메시지 `go2_rt_msgs`다 (2026-10-10, 아래 "로봇 경계 ROS2 메시지"). JSON도 선택지로 남겼다.

**나눈 일**
```
C++ 코어 rt/rt_core (실시간 루프)                     Python 관리 프로세스 sim/rt_link.py (실시간 아님)
  20 ms마다 (절대 시각 clock_nanosleep)                  모델(.mjb)·시작 상태·센서 편향 준비, 코어 띄우기
   1. 로봇 상태 측정 (센서 모델) ──LowState──▶  공유 메모리  ──▶ 보행 알고리즘 control/ (지금 코드 그대로)
   2. 최신 관절 명령 고르기      ◀──LowCmd──   /dev/shm    ◀──  관절 명령
   3. 물리 10스텝 (PD 모터 -> mj_step)            ◀── 센서 잡음 (미리, Python과 같은 난수)
   4. 참값·타이밍 기록          ──참값 링──▶               ──▶ 넘어짐 판정, MOP, 이벤트(이동 명령, 고장)
```
- 코어는 시작 전에 메모리를 잠그고(`mlockall`), CPU를 고정하고, SCHED_FIFO로 돈다. 루프 안에서는 할당·입출력·잠금을 하지 않는다.
  공유 메모리 칸은 seqlock(쓰는 쪽 하나)으로 주고받는다. 규약은 `rt/shm_layout.h`와 `sim/rt_link.py`(ctypes)에 같은 것을 두고 시험으로 대조한다.
- 명령은 직전 주기까지의 상태로 계산된 최신 것을 쓴다 (연결 지연 한 주기, `sim.runner`와 같다). 보행 알고리즘이 늦으면 마지막 명령을
  계속 쓰고 늦은 만큼이 명령 지연 MOP에 드러난다. 링크 두절(마지막 명령 유지 / 감쇠), 배터리 저하, IMU 고장도 코어가 처리한다.
- 센서 잡음은 Python이 `(seed, 표본 번호)` 난수로 미리 만들어 링 버퍼로 넘긴다 (`ProprioSensors.draw_noise`). 그래서 같은 실행은 같은 잡음이다.

**같은 결과** (`test_rt_core.py`)
- Python 시뮬레이터가 실행한 관절 명령을 그대로 넣으면 200스텝 매번 몸통·관절 상태가 비트 단위로 같다 (같은 libmujoco 3.5,
  같은 PD 식과 계산 순서, `-ffp-contract=off`). 로봇 상태 출력은 삼각함수·노름의 마지막 자리 차이로 최대 1.7e-13.
- 보행 알고리즘까지 붙인 lockstep 실행도 Python 실행과 끝 상태가 비트 단위로 같다 (flat_trot: 전진 3.918 m, CoT 2.404).

**실시간 측정** (flat_trot 30초 = 1500주기, 이 PC 기본 설정: 절전 `powersave`, 깊은 대기 상태 C10까지, 코어 격리 없음, 데스크톱 사용 중)

| | Python 루프 (`sim.runner --realtime`과 같은 방식, SCHED_FIFO) | C++ 코어 |
|---|---|---|
| 주기 초과 | 25번 (1.7%) | **0번** |
| 깨어남 지연 평균 / p99 / 최대 | 0.13 / 1.2 / 5.4 ms | **0.07 / 0.26 / 0.74 ms** |
| 한 주기 계산 평균 / p99 / 최대 | 8.7 / 21 / 24 ms | 7.3 / 14 / 19 ms |
| 명령 지연 | – | 항상 20 ms (보행 알고리즘이 매 주기 제때 응답) |

- 계산 시간이 아직 크고 들쭉날쭉한 것은 CPU 절전 때문이다: 같은 물리 10스텝이 CPU가 쉬지 않으면 0.8 ms, 주기마다 쉬면 3.4 ms이고
  가끔 24 ms까지 튄다 (C++ 측정). 잠들지 않고 기다리면(spin) 빨라지지만 커널 RT 스로틀링(1초에 0.95초까지)에 걸려 매초 멈췄다.
  그래서 시간 보장의 다음 단계는 시스템 설정이다 (루트 권한): CPU 주파수 `performance`, `/dev/cpu_dma_latency`로 깊은 대기 상태 금지,
  커널 인자 `isolcpus=4,5 nohz_full=4,5 rcu_nocbs=4,5 irqaffinity=0-3`로 실시간 코어 격리.

**RT 커널과 시스템 설정** (2026-10-09 확인, 이 PC: i5-9400 6코어)

RT 커널은 부팅된 순간부터 항상 켜져 있다 (`PREEMPT_RT`는 컴파일 단계 기능이라 실행 중 켜고 끄는 스위치가 없다). 따로 "활성화"할 것은 없고,
좋아질 여지는 커널 위의 시스템 설정(절전)에 있다.

| 확인 항목 | 이 PC 값 | 뜻 |
|---|---|---|
| `uname -v` | `PREEMPT_RT` | 완전 선점형 실시간 커널로 부팅됨 |
| `/boot/config-$(uname -r)` | `CONFIG_PREEMPT_RT=y` | 실시간 커널 설정 |
| `cat /sys/kernel/realtime` | 1 | 실시간 커널로 동작 중 |
| `ulimit -r` | 99 | 일반 사용자도 SCHED_FIFO 사용 가능 |
| `ulimit -l` | 약 1 GB | 코어의 `mlockall` 가능 |
| CPU 주파수 정책 | `powersave` (800 MHz~4.1 GHz) | 절전: 낮은 클럭 유지 |
| 깊은 대기 상태 | C10까지 (깨어남 최대 890 µs) | 절전: 깨어날 때 늦음 |
| 코어 격리 | 없음 | CPU 5에 다른 작업·인터럽트도 옴 |

부팅할 때마다 확인: `cat /sys/kernel/realtime` (1이면 RT 커널), `uname -v` (`PREEMPT_RT`). 일반 커널(generic, 예: GPU 시험용)로
부팅하면 RT 기능이 없다 (일반 커널의 부팅 옵션 `preempt=full` 등은 선점 정도만 바꾸며 PREEMPT_RT와 다르다).

RT 커널이어도 자동이 아닌 것:
1. **프로그램이 직접 요청해야 실시간으로 돈다.** 보통 프로그램은 RT 커널에서도 일반 스케줄링이다. C++ 코어는 스스로 SCHED_FIFO 80,
   메모리 잠금, CPU 고정을 요청하고 결과를 MOP(`sched_fifo`, `mlockall`)에 남긴다 (지금까지 모두 True). `sim.runner`는 `--rt`일 때만
   (우선순위 50). 두뇌, 관리 프로세스, Chrono, LiDAR 작업 프로세스는 일반 스케줄링이다.
2. **실시간 작업에도 시간 제한이 있다.** 1초 중 0.95초까지만 (`/proc/sys/kernel/sched_rt_runtime_us` 950000). 코어는 주기마다 잠들어
   해당하지 않는다 (잠들지 않고 기다리는 방식을 시험했을 때 여기에 걸려 매초 멈췄다).
3. **절전 설정은 RT 커널과 별개다.** 주파수 정책과 깊은 대기 상태는 그대로라, 남은 계산 시간 튐(최대 19~24 ms)과 가끔의 주기 초과 원인이다.

시스템 설정 (sudo, 직접 실행. 앞의 두 가지는 재부팅하면 원래대로):

| 설정 | 명령 | 되돌리기 | 기대 효과 |
|---|---|---|---|
| 주파수 고정 | `echo performance \| sudo tee /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor` | `powersave`로 같은 명령 | 계산 시간 튐 감소 (물리 10스텝: 쉬지 않으면 0.8 ms, 쉬다 깨면 3.4 ms). Chrono·LiDAR도 빨라질 가능성 |
| 깊은 대기 상태 끄기 (C3~C10) | `for s in /sys/devices/system/cpu/cpu*/cpuidle/state[3-8]/disable; do echo 1 \| sudo tee $s; done` | `echo 0`으로 같은 명령 | 깨어남 지연·계산 최대값 감소 → 주기 초과 감소 |
| 코어 격리 | GRUB `GRUB_CMDLINE_LINUX`에 `isolcpus=4,5 nohz_full=4,5 rcu_nocbs=4,5 irqaffinity=0-3` 추가, `sudo update-grub`, 재부팅 | 지우고 다시 `update-grub` | CPU 5(코어)에 다른 작업·인터럽트가 오지 않음. 가장 확실하지만 부팅 설정 변경 |

- 좋아지지 않는 것: 두뇌·LiDAR·Chrono의 계산량 자체 (최고 클럭 유지로 빨라질 수는 있다. HMMWV 멈춤이 얼마나 줄지는 재 봐야 안다).
  shm 두뇌의 명령 지연은 이미 항상 20 ms.
- 대가: 소비 전력과 발열 증가. 시험할 때만 켜고 끝나면 되돌리거나 재부팅한다.
- 권하는 순서: 재부팅 없는 두 가지를 먼저 켜고 같은 측정(flat_trot 30초의 주기 초과·깨어남·계산 시간, vehicle_crossing 실시간의 Chrono
  멈춤)으로 전후를 비교한 뒤, 부족하면 코어 격리를 검토한다.

**측정 결과** (2026-10-10, shm 두뇌, 화면 없음. 1단계 = 주파수 `performance` + C3~C10 끔, 코어 격리 없음)

| 측정 | 설정 전 (`powersave`, C10까지) | 1단계 후 |
|---|---|---|
| flat_trot 30초: 주기 초과 | 0 | 0 |
| 깨어남 지연 평균 / p99 / 최대 | 0.055 / 0.18 / 0.28 ms | **0.006 / 0.012 / 0.025 ms** (약 1/10) |
| 한 주기 계산 평균 / p99 / 최대 | 6.6 / 13.1 / 16.2 ms | **1.8 / 3.4 / 5.0 ms** (약 1/3) |
| vehicle_crossing 16초 x2: Chrono 멈춤 | 44번 7.2 s / 44번 7.2 s | 44번 7.2 s / 43번 7.1 s |
| Chrono 뒤처짐 최대 | 0.22~0.24 s | 0.22 s |
| 늦은 명령 | 0 | 0 |

- C++ 몸: 20 ms 주기에서 계산 최대가 16.2 -> 5.0 ms로 여유가 크게 생기고, 깨어나는 시각도 거의 정확해졌다. 들쭉날쭉했던 원인은 절전 설정이었다.
- HMMWV 멈춤은 그대로: Chrono는 쉬지 않고 계산하는 프로세스라 절전 설정에서도 이미 최고 클럭으로 돌고 있었다. Chrono는 CPU 계산량이
  한계라 이 설정으로는 빨라지지 않는다. 줄이려면 더 빠른 CPU이거나 Chrono 설정(계산 간격, SCM 영역)을 낮춰야 한다.
- 코어 격리(2단계)는 지금 권하지 않는다: 몸은 이미 20 ms 중 최대 5 ms만 쓰고 주기 초과도 0이다. `isolcpus=4,5`로 두 코어를 떼면
  Chrono, LiDAR 작업 프로세스, 두뇌, 관리 프로세스, RViz가 남은 4코어를 나눠 써 HMMWV 멈춤이 오히려 늘 수 있다. 한다면 코어가 쓰는
  CPU 5 하나만 (`isolcpus=5 nohz_full=5 rcu_nocbs=5 irqaffinity=0-4`, 다른 무거운 작업을 같이 돌릴 때 대비).
- 정리: 실시간 시험 전에 1단계를 켜고, 끝나면 되돌리거나 재부팅한다.

**가시화** (`--rviz`, `--mjviz`): 관리 프로세스가 코어의 참값으로 자기 쪽 MuJoCo 데이터를 맞추고(`mj_forward`) `sim.runner`와 같은
렌더 스트림(`/tf`, `/clock`, 지형, 정보판)을 25 Hz로 발행한다. RViz 설정과 어댑터는 그대로다. 실시간 루프 밖이라 화면이 느려도 코어 주기에는
영향이 없다 (확인: 10초 발행 중 주기 초과 0, 별도 프로세스 두뇌의 늦은 주기 0). 창을 닫으면 끝나고, 끝나면 최종 MOP를 정보판에 남긴다.
실행 폴더 `runs/<시나리오>_rt_<시각>/`에 로그와 `summary.json`(MOP, 코어·두뇌 종류)이 남는다.

**기록** (`timeseries.parquet`, `sim.runner`와 같은 형식): 관리 프로세스가 코어의 참값 링을 읽어 같은 열을 남기고, 실시간 열
(`wake_us`, `compute_us`, `cmd_state_t`)을 더한다. 발 접촉, 몸통 회전, 발 위치는 코어가 물리 스텝 직후 mjData 값을 그대로 넘긴다
(`sim.runner`가 기록하는 값과 같게: 위치를 다시 계산하면 접촉과 몸통 속도가 조금 달랐다). 스텝 수도 `sim.runner`와 같이
"시각 < duration"인 동안으로 센다 (20초 시나리오는 부동소수점 누적으로 1001스텝).

**지형 변경**: 관리 프로세스가 `sim.runner`와 같은 규칙(지형 패치 이벤트, 5 Hz 반영, 발 근처 갱신 보류, 지형 창 이동)으로 지형을 계산하고,
바뀌면 지형 공유 메모리(`<이름>_terrain`: heightfield 값 + 지형 창 위치)로 보낸다. 코어는 다음 제어 주기 시작에 반영한다.
RViz 지형 표시는 관리 프로세스의 지형을 그대로 쓴다.

**lockstep 같은 결과** (`test_recording_matches_runner`): `timeseries.parquet`의 모든 공통 열(80개)과 MOP가 `sim.runner`와 비트 단위로 같다.
flat_trot (cpu, mjx 모델), rough_rut (자국 이벤트), 지형 창 + 실행 중 자국 추가 (dis_console 지형, 10초 이동).

**DIS 콘솔** (`--dis-port`, `--dis-wait`, `--dis-key`, `--dis-host`, `--dis-comm-lost`, 실시간 전용): `sim/dis_server.py`를 그대로 쓴다
(제어권, 인증, 통신 두절, 원본 PDU 기록, 시험 종료 알림). 관리 프로세스가 서버가 넣은 이벤트를 같은 이벤트 목록에서 꺼내 적용하고 적용 시각을
기록하므로 접수 -> 적용 완료 응답과 `scenario_replay.yaml`이 그대로 나온다. 일시정지는 코어의 멈춤 칸으로 처리하고(풀리면 코어가 시계를
다시 맞춤), 종료는 `sim.runner`처럼 그 주기를 마친 뒤 멈춘다. 별도 프로세스 두뇌에 미리 보낸 이동 명령은 실제로 적용되는 시각에 완료로 표시한다.
확인 (`test_dis_console_on_rt_core`, 별도 프로세스 두뇌): 콘솔로 이동·자국·감쇠 링크 두절·예약 종료 -> 남은 `scenario_replay.yaml`을
Python 시뮬레이터(`sim.runner`)로 다시 돌리면 같은 결과 (실시간 실행에서 늦은 명령이 없을 때. 인증·일시정지·배터리까지 넣은 세션도 같았다).

**콘솔 요청을 기록대로 다시 실행하기** (2026-10-11 수정): 실시간 실행과 그 `scenario_replay.yaml` 재실행이 가끔 달랐다
(`test_dis_console_on_rt_core` 한 번 실패, 늦은 명령 0). 실행 도중 시각 없이(`@` 없이) 보낸 요청을 재현해 원인 셋을 찾았다.

| 원인 | 증상 (재현) | 수정 |
|---|---|---|
| 즉시 고장의 끝 시각을 요청 시각부터 셈 | `fault link 0.5 damp`가 한 주기 일찍 끝남. 실시간 0.862 m, 재실행 0.842 m (4번 모두) | 끝 시각 = 적용 시각 + 지속 시간 (`sim.runner`와 같게) |
| 지난 시각이 붙은 즉시 이동 명령 | 두뇌는 아직 처리하지 않은 첫 상태부터 적용해, 어느 상태인지가 타이밍에 따라 갈림 (기록 시각과 어긋날 수 있음) | 다음 스텝 시각으로 정해 보내고 기록. 같은 프로세스 두뇌도 시각 순서 대기열로 (세 두뇌 같은 규칙) |
| 지형 반영이 코어보다 늦음 | 관리 프로세스의 지형 반영이 세계 지도(1201x1201) 전체를 매번 계산해 9~16 ms, 홈 패치는 약 100 ms. 코어가 다음 스텝을 이미 시작해 1~5스텝 늦게 걸림 | 바뀐 셀만 반영 (약 30 -> 0.1 ms), 홈 패치는 그 사각형만 계산·수정 (59 -> 0.2 ms), 시각이 정해진 패치는 1초 미리 계산 |

- 지형 계산 변경은 결과가 이전과 같다: 무작위 패치 150개(홈, 범프, 거친 지형, 경사)로 이전 코드와 같은 지형, 바뀐 셀만 보는 반영 = 전체 비교 규칙
  (`test_commit_on_changed_cells_matches_full_rule`), lockstep 시험 전부 비트 동일 그대로.
- **늦게 걸린 변경 감시** (공유 메모리 규약 10판): 관리 프로세스가 고장 값을 바꿀 때마다 판 번호(`ctl.fault_seq`)를 올리고, 코어는 스텝마다
  자기가 쓴 고장 판과 지형 판을 참값 기록(`TruthEntry.fault_seq`, `terrain_seq`)에 남긴다. 관리 프로세스는 변경이 정한 스텝보다 늦게 걸리면
  세고 경고한다 (MOP `late_applies`). 0이 아니면 그 실행은 재실행과 다를 수 있다 (시험은 늦은 명령·늦게 걸린 변경이 없을 때만 비교).
- 남은 것: 시각 없이 보낸 즉시 패치는 미리 계산할 수 없어, 범프·경사·거친 지형처럼 지도 전체를 바꾸는 패치는 실시간에서 늦게 걸릴 수 있다
  (`late_applies`로 보임). 관리 프로세스가 크게 밀리면(다른 무거운 작업) 고장도 늦을 수 있다. 같은 PC ROS 두뇌는 실제 ROS 지연(가끔 한 주기)이 있어 비교 대상이 아니다.
- 확인 (`test_dis_immediate_events_replay_on_rt_core`): 실행 1초 뒤 시각 없이 이동·홈·감쇠 링크 두절 -> 감쇠 26주기(0.5 s + 복구 주기),
  재실행과 같은 결과. 재현 스크립트로 shm 두뇌 9번 중 늦은 명령이 없던 8번, inproc 2번이 모두 같았다
  (나머지 1번은 시작 직후 늦은 명령 1개로 비교 대상 아님).

**lockstep shm 두뇌가 부하에서 가끔 한 스텝 어긋나던 것** (2026-10-17 수정): 전체 시험 중 `test_brain_transports_and_faults_match_python`이
shm 두뇌에서 한 번 실패했다 (관절 각도 차이 0.00044). 그때 일반 터미널에서 실시간 C++ 코어가 같은 CPU 5번을 쓰고 있었다.
같은 부하(실시간 코어 하나를 띄워 둠)를 만들어 재현하니 8~24번에 1번꼴로 어긋났다.

| 원인 | 수정 |
|---|---|
| 관리 프로세스가 "두뇌가 이 상태로 명령을 냈다"를 명령 칸의 시각(`t`)만 보고 판단했다. 두뇌는 시각을 먼저 쓰고 관절 값 배열을 쓴 뒤 seq를 올리므로, 배열을 쓰는 도중에 코어를 다음 스텝으로 보냈고, 코어는 쓰는 중인 칸을 읽지 못해 직전 명령으로 한 스텝을 돌았다 | `ShmView.cmd_t()`를 seqlock으로 읽는다 (다 쓴 명령만) |
| 코어가 스텝 시작에 상태를 먼저 내보내고 명령을 골랐다. 두뇌가 그 사이 새 상태로 곧바로 새 명령을 쓰면 한 칸짜리 명령 칸에서 실행할 직전 명령이 덮어써질 수 있다 (추가 방어) | 명령을 고른 뒤 상태를 내보낸다 (`rt/rt_core.cpp`, 결과 규칙은 그대로) |

- 확인: 같은 부하에서 30번씩, 고친 코어와 예전 순서의 코어 + 고친 `cmd_t()` 모두 어긋남 0 (`cmd_t()`가 주된 원인).
  inproc·ros 두뇌는 관리 프로세스가 명령을 직접 쓰고 나서 넘어가므로 해당 없다.

**lockstep ROS 두뇌가 가끔 첫 상태에서 멈추던 것** (2026-12-27 수정): 2026-12-25 절벽 감시를 시험하다 `--brain ros` 실행이 한 번
`두뇌가 응답하지 않는다 (t=0.00)`로 끝났다 (다시 돌리면 통과). lockstep은 두뇌가 상태마다 답 (관절 명령 + 상태 추정)을 해야 다음 스텝으로
가는데, ROS2 메시지는 연결이 다 맺어지기 전에 보내면 그냥 사라진다 (휘발 QoS). 첫 상태나 첫 답이 사라지면 30초 기다리다 실패한다.

| 원인 후보 | 수정 |
|---|---|
| 연결 확인이 한 방향만 봤다: 두뇌가 상태·이동 명령 토픽을 구독하는지만 보고, 두뇌가 내는 관절 명령 (`/robot/low_cmd`)을 이쪽이 받는지는 안 봤다 | `RosBrain.ready()`가 세 가지를 다 본다 (`/robot/low_state`·`/cmd_vel_stamped` 구독자, `/robot/low_cmd` 발행자) |
| 그래도 첫 메시지는 사라질 수 있다 (토픽 그래프에 보여도 실제 연결은 조금 늦을 수 있다) | 답이 2초 (`RESEND_S`) 없으면 같은 상태를 다시 보낸다. 두뇌 (`control/ros_node.py`)는 이미 답한 시각의 상태를 다시 받으면 걸음을 다시 계산하지 않고 보낸 명령·추정을 다시 보낸다 (결과가 바뀌지 않는다). 다시 보낸 횟수는 MOP `brain_resends`, 터미널에 처음 한 번 알림 |
| 앞 실행이 끝날 때 두뇌 노드에 종료 신호만 보내고 기다리지 않았다. 곧바로 다음 실행을 띄우면 죽어 가는 옛 노드의 구독을 보고 출발할 수 있다 | `sim.runner`가 보조 프로세스가 끝날 때까지 3초까지 기다린다 (안 끝나면 kill). 오류로 끝나도 같다 (2026-12-25 `atexit`) |

- **정리하면 "양방향 명단 확인 + 답이 없으면 재전송 + 받는 쪽 중복 무시"**다. 엄밀한 핸드셰이크 (ping/pong 메시지를 실제로 주고받기)는 아니다:
  명단 (ROS 그래프)에 보여도 실제 연결은 조금 늦을 수 있어 첫 메시지가 사라질 여지가 남는다. 그 빈틈을 재전송이 막는다
  (첫 상태와 첫 답이 오가는 것이 사실상 핸드셰이크 역할: 첫 답이 와야 다음 스텝으로 간다). 실행 중에 사라지는 메시지도 같은 장치로 막는다.
- **재전송 규칙**: 상태마다 답을 기다리다 2초 (`RESEND_S`)마다 같은 상태를 다시 보낸다. 한 상태에 30초가 지나도 답이 없으면
  `두뇌가 응답하지 않는다 (t=...)`로 끝낸다 (최대 14번쯤 다시 보냄). 터미널 알림은 실행 전체에서 처음 한 번만, 횟수는 MOP `brain_resends`.
- **중복 무시는 무엇에 해당하나**: 동역학 쪽 (C++ 코어의 로봇 상태를 중계하는 `sim.rt_link`)이 보낸 **로봇 상태 `/robot/low_state`를
  같은 것으로 또 받는 경우**다.
  - "같다"는 메시지 내용이 아니라 **상태 시각 (`t`)**으로 본다. 두뇌는 마지막으로 답한 상태 시각을 기억하고, 그와 같거나 이른 상태가 오면
    걸음 계산 (`ctrl.step`)을 하지 않고 그 상태에 보냈던 관절 명령 (`/robot/low_cmd`)과 상태 추정 (`/control/estimate`)을 그대로 다시 보낸다.
  - 필요한 까닭: 재전송하는 쪽은 "답이 안 왔다"만 알고 상태가 사라졌는지 답이 사라졌는지 모른다. 답만 사라졌다면 두뇌는 이미 한 번
    계산했으므로, 다시 계산하면 걸음 시계와 상태 추정이 한 번 더 나아가 결과가 달라진다.
  - 해당하지 않는 것: 이동 명령 (`/cmd_vel_stamped`), 설정 (`/control/setting`), LiDAR 점군은 중복 확인을 하지 않는다 (다시 보내는 것은
    상태뿐이라 두 번 올 일이 없다). 실시간 실행은 상태마다 시각이 새로워 중복이 없고 재전송도 하지 않는다 (lockstep만).
    `sim.runner --controller-node`는 재전송을 하지 않는다.
- **두뇌 노드가 죽으면**: 다시 보낼 때마다 노드 프로세스가 살아 있는지 본다. 죽었으면 30초를 기다리지 않고 바로
  `두뇌 노드가 끝났다 (종료 코드 ...)`로 끝낸다 (0.5초에 노드를 죽인 시험: 3.2초에 끝남). 다른 PC 두뇌 (`--remote-brain`)는 프로세스를 볼 수 없어
  30초 규칙만 쓴다.
- 재현은 안 됐다: 짧은 실행 12번, 앞 실행 (`--controller-node`) 바로 뒤 12번 (무른 흙 + LiDAR + 절벽 감시 포함) 모두 통과. 드문 타이밍 문제라
  원인을 하나로 정하지 못해 위 세 가지를 다 고쳤다.
- 시험 `test_ros_brain_recovers_lost_messages`: 상태 메시지 둘 (0초, 1초)을 처음 보낼 때 일부러 버려도 다시 보내 끝까지 돌고 끝 상태가
  Python 실행과 비트 단위로 같다. 같은 상태를 두 번 보내도 (답이 늦게 온 경우) 걸음은 한 번만 계산해 같다.
- 실시간 (lockstep 아님)은 원래 기다리지 않으므로 해당 없다. `sim.runner --controller-node`도 답이 늦으면 직전 명령으로 진행해 멈추지 않는다.

**LiDAR·지형 인지 보행** (`controller.perception.sensor`가 있는 시나리오):
```
C++ 코어 ──참값 링(스텝 직후 바디 위치)──▶ 관리 프로세스: 스캔 차례 판단 (10 Hz) ──렌더 스트림(지형 패치, 바디 포즈)──▶ LiDAR 작업 프로세스
                                                                                                    (sim/rt_sensor.py, CPU 레이캐스트)
두뇌 ◀── 스캔 (inproc: 함수, shm: 스캔 공유 메모리 <이름>_scan, ros: /sensors/<이름>/points) ◀── 관리 프로세스 ◀── 스캔
```
- 스캔 한 번이 이 PC에서 약 98 ms(최대 107 ms)다. 관리 프로세스 안에서 계산하면 10 Hz만으로 실시간을 넘쳐 같은 프로세스 두뇌가 밀렸고
  (12초에 0 m), 작업 프로세스 하나로는 스캔이 쌓였다 (두뇌 도착까지 평균 0.4~0.56초). 그래서 실시간에서는 작업 프로세스 2개가 번갈아
  계산한다. 둘 다 밀려 있으면 그 스캔은 건너뛴다 (실제 LiDAR 드라이버의 프레임 버림과 같다, MOP `scan_dropped`).
  잡음은 스캔 번호로 정해지므로 어느 작업 프로세스가 계산해도 같은 점군이다.
- 실시간에서 스캔은 계산 시간만큼 늦게 두뇌에 도착한다 (MOP `scan_delay_ms_mean/max`). 두뇌는 스캔 시각의 자기 추정 위치로 지도에
  넣으므로 늦게 와도 위치는 맞다 (lockstep에서 스캔을 0/100/200 ms 늦게 넣어도 전진 3.71/3.64/3.68 m, 넘어짐 없음).
- LiDAR 끊김 고장(`lidar_blackout`)은 관리 프로세스가 스캔을 보낼 때 거른다. 원시 점군은 `sim.runner`처럼 `<센서>.npz`로 남는다.
- 상태 추정 기록: 별도 프로세스 두뇌(shm)는 추정값과 가속 제한 뒤 명령을 공유 메모리 추정 칸으로, ROS2 노드는 `/controller/estimate`로
  넘긴다. lockstep에서는 이것까지 받은 뒤 기록한다.
- 화면: 알고리즘 지형 지도와 디딜 곳 표시는 inproc(관리 프로세스가 발행)과 ros(노드가 발행)에서 나온다. shm은 로봇·지형·점군·odom 정렬만 나온다.
- lockstep 같은 결과 (`test_perception_matches_runner`): rut_crossing + 4~5초 LiDAR 끊김, 세 두뇌 모두 `timeseries.parquet` 모든 열과
  스캔 점이 `sim.runner`와 비트 단위로 같다.
- 실시간 12초 (rut_crossing, lockstep 전진 3.71 m)

| 두뇌 | 전진 | 늦은 주기 | 명령 지연 최대 | 스캔 지연 평균 / 최대 | 건너뛴 스캔 |
|---|---|---|---|---|---|
| shm (3번) | 3.70 / 3.74 / 3.74 m | 0 / 600 | 20 ms | 93~96 / ~460 ms | 4~5 / 120 |
| inproc | 3.65 m | 28 / 600 | 580 ms | 99 / 660 ms | 5 / 120 |

  inproc은 두뇌와 관리 작업(기록, 스캔 전달, 화면)이 한 프로세스라 가끔 밀린다. 지형 인지 보행은 shm 또는 ros를 쓴다.

**Chrono** (HMMWV, SCM 변형 지면, 발자국):
- 관리 프로세스가 `sim.runner`와 같은 자리(다음 스텝의 이벤트 뒤, 지형 갱신 전)에서 Chrono와 교환한다: 로봇 위치(차량 양보 판단)와
  스텝마다 코어가 넘긴 발 위치·평균 수직력(발자국)을 보내고, 차량 포즈와 흙 높이를 받는다. 흙 높이는 지형 원천에 들어가 지형 공유 메모리로
  코어에 간다. 개체 투입·제거(`create_entity`, `remove_entity`), 흙 바꾸기(`set_soil`) 이벤트, 차량 근접 이벤트, 차량 최소 거리와
  지형 변형 MOP, 기록의 차량 열, 화면·LiDAR의 차량도 같다.
- 화면(`--rviz`, `--mjviz`)을 띄우면 lockstep도 벽시계보다 앞서지 않게 맞춘다 (`sim.runner --rviz`와 같은 속도. 없으면 최대 속도로
  돌아 빨리 감기처럼 보였다). 계산 결과는 같다.
- lockstep: 교환마다 Chrono 결과를 기다린다. `sim.runner`와 비트 단위로 같다.
- 실시간 (2026-10-09 결정: 기다리지 않는 교환 + 뒤처짐 상한): 몸은 20 ms마다 돌고, Chrono 결과가 아직 없으면 직전 지형·차량 포즈를 쓴다.
  Chrono가 0.2 s(`--chrono-max-lag`) 넘게 뒤처지면 몸(코어)을 일시정지 칸으로 잠깐 멈추고, 절반까지 따라잡으면 다시 돈다. 그동안 두뇌도
  새 상태가 없어 같이 멈춘다. 세계 시간이 Chrono 속도로 느려지는 대신 차와 로봇이 0.2 s 안의 같은 시각에 있다. 멈춘 횟수·시간은 MOP
  `chrono_holds`, `chrono_hold_s`, 뒤처짐은 `chrono_lag_s_max`, `chrono_lag_s_end`. 결과는 실행마다 조금 다르다 (결과 도착 시각에 따라).
- 상한이 없으면(`--chrono-max-lag 0`, 처음 구현) 이 PC에서 HMMWV가 10초에 3~5초 뒤처져 늦게 왔고, 로봇이 이미 차 진로에 들어선 뒤라
  차가 로봇을 뚫고 지나갔다 (차와 로봇에는 물리 작용이 없다. vehicle_crossing 16초에 로봇이 차체 범위 안에 있던 주기 490).
  HMMWV 시나리오(vehicle_crossing, vehicle_crossing_soft, hmmwv_follow)에는 양보(`yield_to_robot`)도 켰다 (lockstep 결과는 그대로).

| 이 PC 실시간 (shm 두뇌) | Chrono 뒤처짐 최대 | 멈춤 | 차체와 겹친 주기 | 차량 최소 거리 (lockstep) |
|---|---|---|---|---|
| footprints 10초 | 0 s (Chrono가 실시간의 약 4.5배 빠름) | 0 | – | – |
| vehicle_crossing 16초 | 0.22 s | 43번, 7.1 s | 0 | 1.94 m (2.02 m) |
| vehicle_crossing, 상한 없음 | 5.3 s | – | **490** | 1.52 m |
| vehicle_crossing_soft 16초 | 0.22 s | 25번, 4.2 s | 0 | 1.88 m (1.97 m) |

  멈춤은 한 번에 약 0.17 s라 화면이 1초에 2~3번 살짝 멈칫한다. 성능 좋은 PC나 시스템 실시간 설정에서는 멈춤이 줄어든다.
- DIS 콘솔 + Chrono (dis_chrono, dis_footprints)도 이 경로에서 실시간으로 돈다 (`test_dis_chrono_realtime_on_rt_core`: 콘솔로 흙 soft,
  차량 투입, 예약 종료, 뒤처짐 0.3 s 미만). 실시간 Chrono라 `scenario_replay.yaml`을 `sim.runner`로 다시 돌린 결과와는 조금 다르다.
- 맞추다 찾은 것: 발 하나에 접촉점이 여럿이면(패인 발자국) 코어의 발 수직력 덧셈 순서가 Python과 달라 마지막 자리가 달랐다
  (2.6초부터 갈라짐) -> 스텝마다 발별 합을 먼저 내고 누적하게 고쳤다. 마지막 스텝 뒤에 다음 스텝 준비(이벤트, Chrono 교환, 지형)를
  하던 것도 `sim.runner`처럼 하지 않게 했다 (지형 변형 MOP가 달랐다).
- lockstep 같은 결과 (`test_chrono_matches_runner`): footprints, dis_chrono + 흙 soft·차량 투입·제거·LiDAR 지형 인지 보행
  (inproc, shm)에서 `timeseries.parquet` 모든 열, 차량·변형 MOP, 스캔 점이 `sim.runner`와 비트 단위로 같다.

**Python만 실행(`sim.runner`)과 비교** (2026-10-09)

| | Python만 (`sim.runner`) | C++ 실시간 코어 (`sim.rt_link`) |
|---|---|---|
| 몸 (물리, PD 모터, 센서 모델) | Python 루프 안 | C++ 별도 프로세스 (SCHED_FIFO, CPU 고정, 메모리 잠금) |
| 두뇌 (보행 알고리즘) | 같은 루프 안, 또는 ROS2 노드 (`--controller-node`) | inproc / shm 별도 프로세스 / ros 노드 (다른 PC 가능) |
| 관리 (이벤트, 지형, 판정, 기록, 화면, DIS) | 같은 루프 안 | Python 관리 프로세스 |
| LiDAR | 같은 루프 안에서 계산 (또는 `--sensor-node`) | 작업 프로세스 2개 |
| Chrono | 별도 프로세스, 매번 기다림 | 별도 프로세스. lockstep은 기다림, 실시간은 기다리지 않음 |

| | Python `--realtime` | C++ lockstep | C++ 실시간 |
|---|---|---|---|
| 시간 | 벽시계에 맞추려 하지만 늦으면 세계 전체가 같이 늦어짐 | 시뮬레이션 시간 (화면이 있으면 벽시계보다 앞서지 않게만) | 몸은 20 ms마다 반드시 돎 |
| 두뇌가 늦으면 | 몸도 기다림 | 몸도 기다림 | 몸은 마지막 명령 유지, 늦은 만큼 명령 지연 MOP |
| 결과 | 결정적 (lockstep과 같음) | `sim.runner`와 비트 단위로 같음 | 실행마다 조금 다름 (실제 로봇과 같은 성격) |

Python의 "실시간"은 화면 속도만 맞춘 lockstep에 가깝다: 결과는 같지만 로봇이 실제 시간에 쫓기는 상황은 재현하지 못한다.

| 이 PC 실시간 | Python `--realtime` | C++ 실시간 (shm 두뇌) |
|---|---|---|
| flat_trot | 실시간 속도, 늦음 0 (30초 루프 측정: 주기 초과 25번, 깨어남 지연 최대 5.4 ms) | 주기 초과 0, 깨어남 지연 최대 0.74 ms, 명령 지연 항상 20 ms |
| rut_crossing + LiDAR 12초 | 0.8배, 600주기 모두 늦음, 끝에 3.0 s 뒤처짐, 전진 3.708 m (lockstep과 같음) | 실시간 유지, 늦은 명령 0, 스캔 약 95 ms 늦게 도착·120개 중 4~5개 건너뜀, 전진 3.70~3.74 m |
| vehicle_crossing 16초 | 0.76배, 끝에 5.2 s 뒤처짐 (벽시계 약 21 s), 차량 최소 2.02 m | Chrono 뒤처짐 0.22 s 안, 대신 43번 합계 7.1 s 멈춤 (벽시계 약 23 s), 늦은 명령 0, 차량 최소 1.94 m |

HMMWV는 이 PC에서 Chrono가 실시간보다 느려 어느 쪽도 진짜 실시간은 아니다. Python은 계속 조금씩 늦어지고, C++는 도는 동안 몸·두뇌가
20 ms 주기를 지키는 대신 가끔 통째로 멈춘다.

| 기능 | 어디에 |
|---|---|
| `--view` (MuJoCo 뷰어 일시정지·한 스텝), `--start-paused`, `--sensor-node` (센서 ROS2 노드), `--sensor` (C++는 `--set sensors=...`) | Python에만 |
| shm 두뇌, 다른 PC 두뇌 (`--remote-brain`), 실시간 타이밍 MOP (깨어남·계산 시간, 주기 초과, 명령·스캔 지연, Chrono 뒤처짐), LiDAR 프레임 버림, Chrono 뒤처짐 상한 | C++에만 |
| 시나리오 파일, 기록 형식 (`timeseries.parquet`, MOP), RViz 화면, DIS 콘솔, 고장, 지형 변경, `--variant` | 같음 |

| 쓰임 | 권장 |
|---|---|
| 알고리즘 비교, 회귀 시험, 학습 데이터, 재현 | `sim.runner` 또는 `sim.rt_link --lockstep` (같은 결과. 뷰어 일시정지가 필요하면 `sim.runner`) |
| 실제 로봇처럼 시간에 쫓기는 시험 (두뇌·센서·통신 지연, 다른 PC 두뇌, DIS 콘솔 개입) | C++ 실시간 |
| 이 PC에서 HMMWV 결과 비교 | `--lockstep` |

**내부 구조 비교**
```
Python만 (sim.runner)                       C++ 실시간 코어 (sim.rt_link)
┌────────────────────────────┐              ┌──────────────┐  /dev/shm   ┌──────────────────────────────┐
│ 한 프로세스, MjData 1개      │              │ rt/rt_core   │◀──────────▶│ 관리 프로세스 (Python)          │
│  물리 + PD 모터 + 센서 모델  │              │  MjData (진짜)│            │  MjData (거울: 참값을 복사)     │
│  보행 알고리즘              │              │  물리, PD,    │            │  이벤트, 지형, 판정, 기록, 화면, │
│  이벤트, 지형, 판정, 기록    │              │  센서 모델    │            │  DIS, Chrono 교환              │
│  화면, DIS, LiDAR           │              └──────────────┘            └──────────────────────────────┘
└────────────────────────────┘                                              ▲ 함수 / shm / ROS2
                                   두뇌 (inproc: 관리 안, shm: control/rt_brain.py, ros: control/ros_node.py)
                                   LiDAR 작업 프로세스 2개 (sim/rt_sensor.py), Chrono 서버
```
- MuJoCo 데이터: Python은 하나를 모두가 직접 읽고 쓴다. C++는 진짜 물리가 코어에만 있고, 관리 프로세스의 것은 참값을 복사한 거울이다
  (화면, DIS, LiDAR용. 물리 진행 안 함). 기록·판정은 거울에서 다시 계산하지 않고 코어가 스텝 직후 넘긴 값(접촉, 몸통 회전, 발 위치,
  바디 포즈)을 쓴다 (다시 계산하면 접촉과 속도가 조금 달랐다).
- 한 제어 주기(20 ms)의 순서:

| 순서 | Python `Simulation.step_control` | C++ 코어 | C++ 관리 프로세스 (`drain_truth`, 참값 한 개마다) |
|---|---|---|---|
| 1 | DIS 요청, 이벤트 적용 | 멈춤 칸 확인, 시각까지 대기 | 기록 |
| 2 | Chrono 교환 | 지형 공유 메모리 반영 | 발 하중을 Chrono로 |
| 3 | 지형 갱신 (5 Hz) | 센서 측정 → LowState 쓰기 | LiDAR 차례면 작업 프로세스로 |
| 4 | 센서 측정 → 두뇌 → 관절 명령 | 명령 고르기 (조건에 맞는 최신 것) | 다음 스텝 이벤트 적용 |
| 5 | 물리 10스텝 | PD + 물리 10스텝 | Chrono 교환 |
| 6 | 발 하중을 Chrono로 | 참값 링에 쓰기 | 지형 갱신 → 지형 공유 메모리 |
| 7 | LiDAR | | DIS 보고, 화면 |
| 8 | 기록, 판정 | | |

  관리 프로세스는 "스텝 k 결과 처리"와 "k+1 준비"를 함께 하며, Python과 같은 순서라 lockstep이 같다. 두뇌는 몸 루프 밖에서 계산하고,
  실시간에서는 몸이 기다리지 않는다.

| 정보 | Python | C++ |
|---|---|---|
| 로봇 상태 → 두뇌 / 관절 명령 → 몸 | 함수 반환값 / 인자 | shm `state` / `cmd` 칸 (seqlock) |
| 운용자 이동 명령 | `controller.set_command()` | inproc 함수, shm 명령 링(적용 시각), ros `/cmd_vel_stamped` |
| 고장 | `faults` 딕셔너리를 `robot_io`가 읽음 | shm `ctl` 칸 (`torque_scale`, `fault_gyro`/`fault_att`, `link_mode`) |
| 센서 잡음 | 루프 안 난수 | 미리 만든 잡음 링 (`draw_noise`, 같은 값) |
| 지형 | heightfield에 직접 씀 | 지형 shm, 코어가 다음 주기 시작에 복사 |
| 참값 (판정·기록) | 자기 MjData | 참값 링 1024칸 |
| LiDAR 점군 → 두뇌 | 함수 | inproc 함수, shm 스캔 shm, ros 토픽 |
| 상태 추정 → 기록 | 객체 속성 | shm `est` 칸, ros `/controller/estimate` |
| 일시정지 | 루프가 멈춤 | shm `freeze` 칸 (풀리면 코어가 시계를 다시 맞춤) |

- 같은 뜻, 다른 구현:

| 항목 | Python | C++ |
|---|---|---|
| 명령 지연 한 주기 | 명령 큐 (`link_queue`) | 코어가 "직전 상태 시각 이하로 계산된 명령"만 받고, 없으면 마지막 명령 유지 |
| 링크 두절 뒤 | 큐를 비움 | 두절 이후 계산된 명령만 받음 (`min_cmd_t`) |
| 시간 맞추기 | 루프 끝 `time.sleep` | `clock_nanosleep` 절대 시각 + 메모리 잠금·CPU 고정·SCHED_FIFO, 루프 안 할당·입출력·잠금 없음 |
| LiDAR | 루프 안 `sense()` (한 번 98 ms 막음) | 작업 프로세스 (lockstep은 기다리고, 실시간은 도착하는 대로) |
| Chrono | 매 교환 기다림 | lockstep은 기다림, 실시간은 기다리지 않고 0.2 s 넘게 뒤처지면 코어를 멈춤 |
| 발 수직력 합 | 스텝마다 발별 합 → 누적 | 같은 순서로 맞춤 |
- 함께 쓰는 코드: C++ 경로도 `Simulation`을 만들지만 물리는 돌리지 않는다 (모델·지형·설정·기록기용). 두뇌(`ControllerNode`), `Terrain`,
  `Recorder`, DIS 서버, `ChronoLink`, `SensorRenderer`, ROS2 발행, 시나리오 형식이 같은 코드다. C++로 새로 쓴 것은 `rt/rt_core.cpp`의
  몸(물리, PD 모터, 센서 모델, 고장 적용)뿐이다.
- 대가: 상태가 두 곳(진짜와 거울)에 있고, 규약을 C++·Python 양쪽에 맞춰 두어야 하며, 같은 결과를 내려면 순서·계산 방식을 하나씩 맞춰야
  한다 (그렇게 찾은 차이: 발 수직력 덧셈 순서, 마지막 스텝 뒤 처리, 두뇌 종료 경쟁 상태).

**빌드** (mj_ros 환경)
```bash
python -m sim.rt_link --build          # = 아래 두 줄 (실행 파일이 없으면 sim.rt_link가 처음 실행 때 알아서 빌드)
cmake -S rt -B build/rt -DMUJOCO_DIR=$(python -c "import mujoco, os; print(os.path.dirname(mujoco.__file__))")
cmake --build build/rt                 # rt_core.cpp, shm_layout.h를 고친 뒤에는 이것만
./build/rt/rt_core --layout            # C++ 쪽 공유 메모리 규약. python -m sim.rt_link --layout과 같아야 함
```
- MuJoCo는 mj_ros pip 패키지의 `libmujoco.so`와 헤더에 링크한다 (Python 시뮬레이터와 같은 라이브러리 = 같은 물리).
  `-O2 -ffp-contract=off`: FMA 축약을 막아 numpy와 같은 부동소수점 계산 순서. 필요: cmake 3.16 이상, C++17 컴파일러.
- `rt/shm_layout.h`를 고치면 `rt/shm.py`도 같이 고친다 (`test_layout_matches_cpp`가 대조).

**코드 구성**

| 파일 | 역할 | 줄 수 |
|---|---|---|
| `rt/rt_core.cpp` | 몸 (C++, 유일한 C++ 코드): 20 ms 주기 보장, 물리, PD 모터, 센서 모델, 고장 적용 | 328 |
| `rt/shm_layout.h` | 공유 메모리 규약 (C++ 쪽) | 149 |
| `rt/shm.py` | 같은 규약의 Python 쪽 (ctypes 구조체) | 289 |
| `sim/rt_link.py` | 관리 프로세스: 코어 실행·설정, 이벤트, 지형, 판정, 기록, 화면, DIS, Chrono, 두뇌 연결 | 826 |
| `sim/rt_sensor.py` | LiDAR 작업 프로세스 | 96 |
| `control/rt_brain.py` | shm 두뇌 프로세스 | 63 |

`rt_core.cpp` 안: 시작(모델·공유 메모리 열기, 메모리 잠금, CPU 고정, SCHED_FIFO) → 루프마다 [멈춤 확인·대기 → 0. 지형 반영 →
1. 로봇 상태 측정 (잡음, 편향, IMU 고장) → 2. 실행할 명령 (지연 한 주기, 마지막 명령 유지, 링크 두절) → 3. 물리 (PD, 배터리 저하,
`mj_step` 10번, 에너지, 발 수직력) → 4. 참값·타이밍 기록]. 몸 계산은 Python 몸(`sim/robot_io.py`, `sensors/proprio.py`)을 옮긴 것이라
한쪽을 고치면 다른 쪽도 같이 고쳐야 lockstep 결과가 같다 (어긋나면 `test_rt_core.py` 비트 동일 시험에서 드러남).

**Python과 C++ 코어의 연결**: Python이 C++를 라이브러리로 부르지 않는다 (함수 호출, pybind11 없음). `rt_core`는 독립 실행 파일이고,
`sim/rt_link.py`가 별도 프로세스로 띄운 뒤 공유 메모리(`/dev/shm`)로만 주고받는다. ctypes는 C++ 함수 호출이 아니라 메모리 모양을 맞추는 데만 쓴다.
```
sim/rt_link.py (Python)                                   build/rt/rt_core (C++)
  ① 모델 저장 build/rt/model_<pid>.mjb ───────────────────▶ mj_loadModel
  ② 공유 메모리 생성 (/dev/shm/go2_rt_<pid>, _terrain, _scan),
     설정 칸 채움 (발 geom, 제어 주기, 스텝 수, 토크 한계, 센서 편향, 시작 자세, CPU, 우선순위), 잡음 링 채움
  ③ subprocess.Popen([rt_core, 모델, 이름, 이름_terrain]) ─▶ shm_open + mmap (magic·version·크기가 다르면 종료)
  ④ ctl.start = 1 ─────────────────────────────────────────▶ 루프 시작
     주기마다: state 읽기 ◀── / cmd 쓰기 ──▶ / ctl 쓰기 (고장, 일시정지, lockstep 허락) ──▶ /
               지형 shm 쓰기 ──▶ (다음 주기 반영) / 참값 링 읽기 ◀── (판정, 기록, 화면)
  ⑤ ctl.stop = 1 ──────────────────────────────────────────▶ 루프 끝, stats.done = 1, 종료
     공유 메모리 삭제, 모델 파일 정리
```
- 프로세스를 나눈 이유: Python(GIL, 가비지 컬렉션)의 멈춤이 C++ 루프로 번지지 않게, 코어만 SCHED_FIFO·메모리 잠금·CPU 고정.
  코어는 공유 메모리만 보므로 두뇌가 어디 있든 (inproc / shm / ros) 코어 쪽은 바뀌지 않는다.

**두뇌 연결: 로봇 상태와 관절 명령의 길**
```
inproc:  C++ 코어 ──shm──▶ rt_link (안에서 두뇌 함수 호출) ──shm──▶ C++ 코어
shm:     C++ 코어 ──shm──▶ rt_brain.py ──shm──▶ C++ 코어          (rt_link는 이 길에 없다)
ros:     C++ 코어 ──shm──▶ rt_link ──ROS2──▶ ros_node.py ──ROS2──▶ rt_link ──shm──▶ C++ 코어   (rt_link가 중계 = proxy)
```
`rt_link`는 코어를 띄우고 설정·감독하는 관리자다. 제어 고리의 중계자(proxy)는 ros 방식에서만이고, inproc은 두뇌를 품고, shm은 옆에서 거든다.

| 단계 (shm 방식) | `rt_link` (`ShmBrain`) | `control/rt_brain.py` |
|---|---|---|
| 시작 | `python -m control.rt_brain --shm <이름> --scenario <복사본>` 실행 | 같은 공유 메모리를 엶, 시나리오 controller 절로 `ControllerNode` 생성 |
| 준비 | `ctl.brain_ready`를 기다린 뒤 코어 시작 | 준비되면 `ctl.brain_ready = 1` |
| 주기마다 | 하지 않음 (`on_state`가 비어 있음) | `state` 읽기 → 두뇌 계산 → `cmd` 쓰기 |
| 이동 명령 | 적용 시각을 붙여 명령 링에 1초 앞서 넣음 | 링에서 꺼내 두었다가 그 시각 상태부터 적용 |
| LiDAR | 스캔을 스캔 shm에 씀 | 상태보다 먼저 읽어 두뇌에 넣음 |
| 기록용 | `est` 칸을 읽음 (상태 추정, 가속 제한 뒤 명령) | 명령을 쓰기 직전 `est` 칸에 씀 |
| lockstep | 코어를 한 스텝 진행, `cmd` 시각이 그 상태 시각이 될 때까지 기다림 | 똑같이 동작 (lockstep인지 모름) |
| 끝 | 두뇌 종료를 기다림 (3초 뒤 강제 종료), 로그 `rt_brain.log` | `stats.done`이고 남은 상태가 없으면 끝 |

| 공유 메모리 칸 | 쓰는 쪽 | 읽는 쪽 |
|---|---|---|
| `state` (로봇 상태) | 코어 | 두뇌 |
| `cmd` (관절 명령) | 두뇌 | 코어, `rt_link` (lockstep 대기) |
| `est` (상태 추정) | 두뇌 | `rt_link` |
| 명령 링 (이동 명령) | `rt_link` | 두뇌 |
| 스캔 shm | `rt_link` | 두뇌 |
| `ctl` (고장, 일시정지, lockstep 허락) | `rt_link` | 코어 |
| 참값 링 | 코어 | `rt_link` |

칸마다 쓰는 쪽이 하나라 잠금 없이 seqlock만 쓴다.

**왜 shm 두뇌는 `rt_link`를 거치지 않게 했나**
- `rt_link`는 기록, 화면, DIS, 지형, Chrono 같은 무거운 일을 하는 Python 프로세스라 가끔 밀린다. 상태와 명령이 그 사이를 지나가면
  `rt_link`가 밀릴 때 명령도 같이 늦어진다. inproc에서 실제로 그랬다: LiDAR 실시간 12초 실행에서 늦은 주기가 inproc 28/600, shm 0/600.
  shm 두뇌는 코어와 직접 이어져 있어 `rt_link`가 밀려도 제어 고리에 영향이 없다.
- `rt_brain.py`는 `sim/`를 import하지 않는다. 시뮬레이터 코드 없이 공유 메모리 규약(`rt/shm.py`)과 두뇌 코드(`control/`)만 쓰므로,
  실제 로봇의 상위 제어기와 같은 자리에 있다.

**inproc 방식에도 `rt_brain.py`와 같은 일을 하는 코드가 있나**: 있다. 다만 `rt_brain.py`를 복사한 것이 아니고, 두 쪽 모두 같은 두뇌 객체
`ControllerNode`(`control/node.py`)를 부른다. 다른 것은 그 객체를 부르는 "껍데기"뿐이고, inproc에서는 그 껍데기가 `rt_link`의
`InprocBrain` 클래스와 주 루프에 나뉘어 들어 있다.
- 이것이 가능한 이유: `run()`은 두뇌 방식마다 같은 이름의 메서드(`ready`, `command`, `on_state`, `on_scan`, `poll`, `cmd_t`)를 가진
  클래스(`InprocBrain`, `ShmBrain`, `RosBrain`)를 쓴다. 어느 방식이든 같은 메서드를 부르고, inproc은 두뇌를 직접 부르고, shm은 공유
  메모리에 넣기만 하고 계산은 `rt_brain.py`에 맡기며, ros는 ROS2로 중계한다.

대응 관계:

| 하는 일 | `rt_brain.py` (shm) | `rt_link.py` (inproc) |
|---|---|---|
| 두뇌 만들기 | `ControllerNode(spec, cfg, policy, lidars)` | `Simulation`이 만든 `sim.controller` |
| 새 상태 확인 | 자기 루프에서 `read_state()`, 스텝 번호 비교 | 주 루프에서 같게, 바뀌면 `br.on_state(ls)` |
| 계산 → 명령 | `node.step(ls)` → `view.write_cmd()` | `InprocBrain.on_state`: `node.step(ls)` → `link.write_cmd()` |
| 이동 명령 | 명령 링 → 그 시각 상태에서 `node.set_command()` | 이벤트 적용(`apply_events`) 때 바로 `node.set_command()` (그 시각 상태보다 먼저, `sim.runner`와 같은 순서) |
| LiDAR | 스캔 shm → `node.on_scan()` | 스캔 받는 곳(`deliver_scans`)에서 바로 `node.on_scan()` |
| 상태 추정 | `est` 칸에 씀 | 필요 없음 (기록 때 `node.est`를 직접 읽음) |
| 준비 신호 | `brain_ready = 1` | 필요 없음 |
| lockstep 대기 | 두뇌는 모름 | 같은 프로세스라 `on_state`가 끝나면 명령이 이미 있음 |

`rt_brain.py`는 두뇌만 도는 전용 루프이고, inproc은 그 루프를 `rt_link` 주 루프(기록, LiDAR 전달, 화면, DIS 사이사이)에 끼워 넣은 형태다.
그래서 inproc은 관리 작업이 밀리면 명령도 늦어진다. 결과는 lockstep 세 방식이 비트 단위로 같다.

## 로봇 경계 ROS2 메시지 (`go2_rt_msgs`, 2026-10-10)

두뇌(상위 제어기)를 ROS2 노드로 돌릴 때(`sim.runner --controller-node`, `sim.rt_link --brain ros`) 주고받는 세 토픽의 형식이다.

| 토픽 | 방향 | 커스텀 메시지 (typed) | JSON (처음 방식) |
|---|---|---|---|
| `/robot/low_state` | 몸 -> 두뇌 | `go2_rt_msgs/LowState` | `std_msgs/String` |
| `/robot/low_cmd` | 두뇌 -> 몸 | `go2_rt_msgs/LowCmd` | `std_msgs/String` |
| `/control/estimate` | 두뇌 -> 판정자 (진단) | `go2_rt_msgs/Estimate` | `std_msgs/String` |

나머지(`/cmd_vel_stamped` TwistStamped, `/sensors/<이름>/points` PointCloud2, `/robot/imu` Imu, `/robot/joint_states` JointState)는 처음부터 ROS2 표준 메시지다.

```bash
python -m control.robot_msgs --build      # 메시지 패키지 빌드 (ros2_ws/src/go2_rt_msgs, colcon + 시스템 ROS2 Humble). 한 번만
python -m control.robot_msgs              # 지금 쓰일 형식 확인
python -m sim.rt_link scenarios/flat_trot.yaml --brain ros                 # 기본 auto: 빌드돼 있으면 typed, 아니면 json
python -m sim.rt_link scenarios/flat_trot.yaml --brain ros --ros-msg json  # 처음 방식
python -m control.ros_node --ros-msg typed --scenario <시나리오>           # 다른 PC의 두뇌: 시뮬레이터와 같은 형식으로
source ros2_ws/install/setup.bash && ros2 topic echo /robot/low_cmd       # ROS2 도구로 필드별 보기 (도구 쪽만 source 필요)
```

**왜 바꿨나** (속도가 아니라 형식): 이 PC에서 JSON 변환은 로봇 상태 899바이트·만들기 23 µs·읽기 20 µs, 관절 명령 389바이트·10/9 µs로
20 ms 주기에 비해 작고, Python JSON은 실수를 손실 없이 주고받아 lockstep도 비트 단위로 같았다. 문제는 JSON 안의 필드 구성이 코드 속
암묵적 약속이라 ROS2에는 "문자열 하나"로만 보인다는 점이다 (사실상 비공식 커스텀 메시지). 정식 메시지로 바꾸면:
- 형식 검사: 필드 이름·배열 길이(`float64[12]`)가 틀리면 보낼 때 오류 (JSON은 받는 쪽에서 실행 중 오류).
- 도구: `ros2 topic echo`, `ros2 bag`이 필드별로 다룬다.
- 다른 언어 두뇌: C++/Python 코드가 자동 생성된다 (JSON 해석 코드 불필요).
- ROS2 표준 메시지만으로는 부족하다: 관절 각도·속도(JointState), IMU(Imu)는 있지만 저수준 모터 명령(kp, kd, 앞먹임 토크)과
  "어느 상태 시각으로 계산한 명령인가"(`t`, 지연 측정과 lockstep 판정의 기준)를 담는 표준이 없다.

**커스텀 메시지 vs Unitree 메시지** (결정: 안쪽은 커스텀, Unitree는 경계 어댑터로)

| 기준 | 커스텀 (`go2_rt_msgs`) | Unitree (`unitree_go/LowState`, `LowCmd`) |
|---|---|---|
| 벤더 중립 목표 | 맞음 | Go2 전용 (다른 로봇이면 변환 필요) |
| 지연 측정용 상태 시각 `t` | 있음 | 없음 |
| 시뮬레이터에 없는 정보 | 필요한 것만 | 모터 온도, 배터리, 리모컨, CRC, 모터 20칸 등을 채워야 함 |
| 실제 Go2 소프트웨어 연결 | 어댑터 필요 | 그대로 붙음 (Unitree SDK2 제어기를 시뮬레이터에) |
| 형식 변경 주도권 | 우리 | Unitree |
```
우리 두뇌 (control/) ──go2_rt_msgs──▶ 시뮬레이터 (sim.rt_link / sim.runner)
                                            ▲
Go2용 외부 제어기 (Unitree SDK2) ──Unitree 메시지──▶ Unitree 어댑터 노드 (나중, 필요할 때) ──go2_rt_msgs──┘
```
Unitree 어댑터는 실제 Go2용 외부 제어기를 시험할 일이 생기면 만든다 (그때 Unitree 메시지 정의를 직접 확인한다).

**구성**
- `ros2_ws/src/go2_rt_msgs/msg/{LowState,LowCmd,Estimate}.msg`: 정의. 필드는 JSON 때와 같고 실수는 8바이트 그대로라 값이 같다.
  `LowState.step`은 실시간 코어 경로의 주기 번호(없으면 -1). 필드는 추가만 하고 지우거나 뜻을 바꾸지 않는다.
- `control/robot_msgs.py`: 형식 선택(`GO2_ROS_MSG` 환경변수 = `--ros-msg`)과 dict <-> 메시지 변환. 시뮬레이터 쪽(`sim/ros2_bridge.py`)과
  두뇌 노드(`control/ros_node.py`)가 같은 코드를 쓴다. setup.bash를 source하지 않아도 저장소의 `ros2_ws/install`에서 찾아 쓰고
  (라이브러리를 미리 불러옴), 띄우는 두뇌 노드는 환경변수를 물려받는다.
- 두 프로세스의 형식이 다르면 (예: 다른 PC 두뇌를 `--ros-msg json`으로 띄움) `sim.rt_link`가 기다리지 않고 바로 알려 준다.
- 빌드 결과(`ros2_ws/build`, `install`, `log`)는 git에 넣지 않는다.

**배포 (다른 PC의 두뇌)**: 양쪽이 같은 메시지 정의를 가져야 한다. 지금은 저장소에 포함해 두뇌 PC에서 `git clone` 후
`python -m control.robot_msgs --build` (같은 ROS2 배포판 Humble 권장). 다른 팀이 두뇌만 만들게 되면 `go2_rt_msgs`만 별도 저장소로,
여러 PC 설치 관리가 필요해지면 deb 패키지(`bloom`)로.

**일반 터미널에서 확인** (모든 터미널에서 같은 `ROS_DOMAIN_ID`, mj_ros 환경, `~/physics_ai_test`에서)
```bash
# 1. 형식: "로봇 경계 메시지 형식: typed"면 커스텀 메시지가 빌드돼 있음
python -m control.robot_msgs

# 2. ros 두뇌로 실행 (터미널 1). 두뇌 노드 로그 runs/<실행>/controller_node.log 끝에 "robot messages: typed"
export ROS_DOMAIN_ID=77
python -m sim.rt_link scenarios/flat_trot.yaml --brain ros --rviz

# 3. ROS2 도구로 보기 (터미널 2, 2가 도는 동안)
export ROS_DOMAIN_ID=77
source /opt/ros/humble/setup.bash
source ~/physics_ai_test/ros2_ws/install/setup.bash        # 도구가 go2_rt_msgs를 알게 (시뮬레이터·두뇌 노드는 source 불필요)
ros2 topic list -t | grep -E "low_state|low_cmd|estimate"  # go2_rt_msgs/msg/... (json이면 std_msgs/msg/String)
ros2 topic hz /robot/low_state                             # 약 50 Hz
ros2 topic echo /robot/low_cmd --once                      # 필드별로 보임 (json이면 JSON 문자열 한 줄)
ros2 interface show go2_rt_msgs/msg/LowState

# 4. JSON 방식과 비교: 로봇 움직임은 같고, 3의 토픽 타입이 std_msgs/msg/String으로 바뀜
python -m sim.rt_link scenarios/flat_trot.yaml --brain ros --ros-msg json --rviz

# 5. 두뇌를 따로 띄우기 (다른 PC 흉내). 터미널 1: 두뇌 노드, 터미널 2: 시뮬레이터 (노드를 기다림)
python -m control.ros_node                          # 시나리오 설정·메시지 형식은 시뮬레이터에서 받는다 (/robot/brain_config)
python -m sim.rt_link scenarios/flat_trot.yaml --brain ros --remote-brain --ros-msg typed --rviz
#    파일로 주려면: python -m control.ros_node --ros-msg typed --scenario scenarios/flat_trot.yaml
#    두뇌 노드를 --ros-msg json으로 띄우면 시뮬레이터가 바로 "두뇌 노드의 메시지 형식이 다르다 ... --ros-msg typed로 띄울 것"
#    (이때 빈 실행 폴더 runs/flat_trot_rt_<시각>가 생길 수 있다). 노드는 Ctrl+C로 끝낸다
```
- 옵션은 `--scenario`처럼 `--`를 붙인다 (`scenario`만 쓰면 usage 오류).
- 3에서 `ros2_ws/install/setup.bash`를 source하지 않으면 도구가 타입을 몰라 `echo`가 실패한다.

**5의 두 터미널 = 상위 제어기와 로봇 쪽.** 터미널 1은 상위 제어기만이고, 터미널 2는 하위 제어기에 로봇 몸과 시험장까지 들어 있다.

| 터미널 | 실행 | 역할 | 실제 로봇이라면 |
|---|---|---|---|
| 1 | `control.ros_node` | **상위 제어기**(두뇌): 로봇 상태를 받아 보행 알고리즘으로 관절 명령(목표 각도, kp, kd, 앞먹임 토크)을 계산 | 로봇 위나 옆 제어 컴퓨터의 보행 소프트웨어 |
| 2 | `sim.rt_link` -> C++ 코어 `rt_core` | **하위 제어기**: 20 ms마다 명령을 받아 PD 모터 제어, 링크 두절·배터리 같은 안전 동작 | 로봇 안의 저수준 제어 보드와 모터 드라이버 |
| | (같은 C++ 코어 안) | 로봇 몸: 물리, 센서 모델(잡음, 편향, 고장) | 로봇 몸체, 모터, IMU, 발 센서 |
| | `sim.rt_link` 관리 프로세스 | 시험 환경: 이벤트, 지형, Chrono, LiDAR 계산, 넘어짐 판정, 기록, RViz, DIS 콘솔, ROS2 중계 | 시험장과 계측 장비 |

- 두 터미널 사이에는 실제 로봇과 같은 경계의 정보만 오간다. 2 -> 1: 로봇 상태 `/robot/low_state`, LiDAR 점군, 이동 명령.
  1 -> 2: 관절 명령 `/robot/low_cmd`. 터미널 1의 코드는 시뮬레이터(`sim/`)를 모른다.
- 그래서 터미널 1을 다른 PC로 옮기면 상위 제어기를 별도 컴퓨터에 둔 실제 로봇 구성과 같은 형태가 된다.
- 다른 두뇌 방식: `--brain shm`은 상위 제어기가 같은 PC의 별도 프로세스(`control/rt_brain.py`)이고 시뮬레이터가 자동으로 띄운다.
  `--brain inproc`은 상위 제어기가 관리 프로세스 안에 들어가 터미널 하나로 돈다.

**확인**: `test_ros_equivalence.py` 4개(트롯, 정책, 추정 정책, 지형 인지 트롯)가 typed와 json 모두 통과. 실시간 코어 경로의 ros 두뇌
(lockstep 비트 동일, 고장, LiDAR 지형 인지)도 typed로 통과.

## 앞으로 할 일

**지금 남은 일 정리** (2026-12-25. 아래 항목들은 그동안의 기록이고, 여기가 최신 목록이다)

| # | 분야 | 할 일 | 메모 |
|---|---|---|---|
| 1 | 절벽 감시 | ~~Godot 화면과 실제 콘솔로 경고·`CLIFF GUARD OFF` 표시 확인~~ | 2026-12-27 확인 (절벽 빨간 경고·멈춤). 무른 흙 경고가 흰 글씨라 안 띄어 빨간 맨 위 줄로 바꿈 |
| 2 | 절벽 감시 | 옆·뒤·비스듬히 다가가는 절벽 | 지금은 몸통 앞 ±0.3 m 통로만 본다. 뒤쪽은 센서를 더 달아야 한다 |
| 3 | 무른 흙 | ~~무른 흙 경고도 콘솔에 바로 띄우기~~ | 2026-12-27 함 (콘솔과 시뮬레이터 터미널, 위 "바로 알림") |
| 4 | 시험 | ~~ROS 두뇌 첫 시작이 가끔 늦음 ("두뇌가 응답하지 않는다 (t=0.00)")~~ | 2026-12-27 고침 (재현은 안 됨. 양방향 연결 확인, 답이 없으면 다시 보내기, 앞 실행 노드 정리 기다리기. 아래 "lockstep ROS 두뇌가 가끔 첫 상태에서 멈추던 것") |
| 5 | 보행 | 깊은 진흙에서 빠져나오는 걸음새 + 통계 벤치 | 무른 흙·진흙은 첫 걸음에 12~15 cm 빠진다 (위 "종합 현장 시나리오") |
| 6 | 보행 | 바퀴 자국 약한 조건 (5 cm, 0.25 m/s, 75°: 87 %) | 2026-12-09 멈춤. 남은 생각: 자국 근처에서 걸음 주기 늘리기 |
| 7 | 보행 | 차가 지나가는 동안 걷기 | 지금은 서서 기다렸다 건넌다 (차 감시) |
| 8 | 시험 | `test_rt_core.py`의 `test_dis_chrono_realtime_on_rt_core`, `test_ros_equivalence.py`의 `test_perceptive_trot_ros_node_matches_in_process` | 앞의 것: 파일 전체로 돌리면 실패, 혼자 돌리면 통과. 뒤의 것: 2026-12-27 4번 중 1번 어긋남 (전진 1.591 vs 1.543 m). `--controller-node` 러너는 두뇌 답을 한 주기까지만 기다려, 지형 인지 계산이 늦는 순간이 있으면 갈린다 (추정) |
| 9 | 구조 | 러너 나누기 (지휘 / 로봇 시뮬 / 판정) | 아래 "러너가 하는 일" |
| 10 | 구조 | `--controller-node`: 러너가 /cmd_vel을 기록, 차 감시 `guard_*`를 MOP로 | |
| 11 | 화면 | `two_cars_cross`를 Godot로 보기 (지형 LOD 이음새 수정 확인) | 이음새가 보이면 중간 LOD 고리 (약 30 m, 10 cm) |
| 12 | 콘솔 | **시나리오 콘솔 GUI 창** (2026-11-29 정함) | 터미널 콘솔 위에 얹는다 (DIS 주고받기는 그대로). 상태판, 버튼 (출발·정지, `shoe`, `cliff`, 고장, 차), 지도 누르기로 지형 넣기. 창 (tkinter) 또는 웹 화면은 정해야 한다. 즉석 새 차는 고스트 자리가 필요해 함께 나중 |
| 13 | 드론 | **쿼드로터 물리** (2026-11-28 정함) | 지금은 물리 없이 따라다님 (`sim/drone.py`). CPU가 모자라면 `--no-vehicles` |
| 14 | 차 | 궤적 교환: 3대 이상, 90° 말고 다른 각도, 먼 고스트 쉬게 한 절약 측정 | "차는 단순 NPC로" (2026-11-28) 정해서 우선순위 낮음 |
| 15 | 렌더러 | Unreal 연동 | PC를 바꾼 뒤 ([`docs/ue5_integration.md`](docs/ue5_integration.md)) |

**무른 흙과 로봇 발의 쌍방향 상호작용** (2026-10-10 정함, 2026-10-11 1~3단계 구현: 위 "무른 흙과 로봇 발 (`foot_soil`)")
- 방법은 A(MuJoCo 안에서 흙 식)로 했다. B(Chrono 발 대리 구 쌍방향)는 두 엔진이 1~2 ms마다 주고받아 이 PC에서 너무 느리고,
  C(로봇 전체를 Chrono로)는 시험 환경 대부분을 다시 맞춰야 한다. SCM은 1단계 기준값을 만드는 데만 썼다.
- 쟁기질(흙 속을 옆이나 위로 지나가는 발의 저항)도 넣었다 (2026-10-11).
- 남은 것: 쟁기질 비율 맞추기(실측 또는 다른 기준), 탄성 되튐·Janosi 미끄럼.
  발자국 화면 표시, C++ 실시간 코어(4단계), 지역마다 다른 흙, DIS 콘솔 `soil`로 로봇 발 흙 바꾸기(2026-10-17)는 했다.

**맵 서버와 SCM 다짐 전달** (2026-10-24 정리. 설계와 시험 결과는 [`docs/map_server.md`](docs/map_server.md) 5.5, 9절)
- 지금까지: 맵 서버 설계 v0.4.7 (타일, 공유 영역 파임은 min, 운용자 편집은 순서, 오르내리는 칸은 한 엔진이 소유).
  SCM 시험 다섯 가지 (단일 SCM과 비교): 높이 넣기, 위치마다 흙 성질 콜백, 단단한 흙 콜백, 가상 다짐(누르기), 구르는 구.
  결론: 높이만 넘기면 다짐 이력이 없어 새 흙처럼 가라앉는다. 넘겨받은 쪽이 같은 하중으로 한 번 눌러(굴려) 두는 **가상 다짐**이
  기본 후보다. 시험 기록 하나에서 분석 그래프(`conformance/plot_scm_probe.py`)와 Godot 재생(`conformance/replay_scm_probe.py`)이 나온다.
- 다음 (권하는 순서):
  1. ~~가상 다짐의 높이 보정 계산식~~ (2026-10-25 풀림): 앞쪽 SCM의 노드 `sinkage`만큼 올려 넣으면(= 자국 전 높이) 되풀이 없이
     단일 SCM과 같아진다 (누르기·굴리기 모두, `docs/map_server.md` 5.5 "높이 보정 = 앞쪽 SCM의 sinkage"). 넘길 것: 지금 높이, sinkage,
     자국을 만든 하중·물체·경로.
  2. ~~실제 바퀴로 가상 다짐~~ (2026-10-25, 단단한 원통 구동 바퀴로 함): 이력을 알면 바퀴로도 단일 SCM과 같다. 넘길 이력에
     **미끄럼률**이 있어야 견인력이 맞는다 (없으면 33 ~ 35 % 작음). 여러 번 지나간 자리는 순서대로 되풀이하면 같다
     (`docs/map_server.md` 5.5 "구동 바퀴 시험"). 남은 것: 타이어 변형·트레드, HMMWV 바퀴 자국을 실제로 넘겨받기.
  3. ~~맵 서버 1단계 구현~~ (2026-10-25, `sim/map_server.py`): 같은 프로세스 안 모드. 시나리오 13개 모두 이전과 비트 단위로 같다
     (설계 문서 8절 "1단계 결과"). 찾은 것: Chrono는 시나리오의 SCM 패치 밖도 변형한다 (소유 영역을 잡는 규칙이 필요).
     2a (2026-10-25): 별도 프로세스 서버 `python -m sim.map_server_node`, `sim.runner`/`sim.rt_link --map-server`. 시나리오 13개 비트 동일,
     서버와 사본 해시 불일치 0.
     2b (2026-10-25): 늦게 붙기 (스냅샷 + 그 뒤 변경), 관찰자 `python -m sim.map_client --observe` (다른 터미널에서 실행 중에 붙음),
     MOP `map_hash_mismatch`, `map_recv_latency_p95_ms`, `map_apply_latency_p95_ms`.
     2c (2026-10-25): 바탕 파일 `python -m sim.map_base build|verify` (타일 + 매니페스트 해시), 서버 `--base`, init은 타일 해시만
     (1.7 MB -> 874 바이트), `--map-base <폴더>` (미리 만든 바탕, 시작 지형과 다르면 시작하지 않음).
     2d (2026-10-25): `seq` 빈칸 다시 보내기·다시 받기 (10% 일부러 버려도 같아짐), 스냅샷으로 다시 맞추기, 서버 `--save-dir`·`--resume`,
     시뮬레이터 `--map-save` (끝난 지도를 실행 폴더 `map_state/`에), MOP `map_seq_gaps`, `map_gap_delay_max_ms`, `map_lost_changes`. 다시 받을 수 없는 빈칸은 서버가 5 s 뒤 건너뛴다 (늦게 온 파임은 적용,
     소유 영역은 통째로 다시 받음). 2단계 끝.
     3a (2026-10-26): 운용자 편집 `python -m sim.map_edit bump|ramp|rough|rut|set ...` (실행 중인 `--map-server` 시뮬레이터에 다른
     터미널에서). 받은 편집은 `scenario_replay.yaml`에 받은 시각으로 적혀 다시 돌리면 비트 동일. 엇갈린 편집은 서버 번호로 바꿔 맞춘다
     (rebase: 버리지 않음).
     3b (2026-10-26): Godot 렌더러가 지형을 맵 서버에서 받는다 (`--map-server --godot`, 또는 시뮬레이터를 `--map-server --ros2`로
     띄우고 나중에 `python -m viz.godot_launch`: 맵 서버가 있으면 스스로 거기서 받는다). 실행 중 언제 붙어도 같은 지형. 시뮬레이터 스트림이 없으면 Godot 정보판에
     WAITING FOR SIMULATOR.
     3c (2026-10-26): 맵 서버 TCP 입구 (127.0.0.1, ROS2 없는 클라이언트용). `--map-server`면 Chrono 프로세스(Python 3.12)가 SCM 영역의
     소유자로 맵 서버에 직접 쓰고, 시뮬레이터는 교환 시각에 받아 넣는다 (2단계와 비트 동일). 3단계 끝.
     **앞으로 할 일** (2026-11-01 기준, 설계 8절 "4단계 시제품 결과"). 4단계의 물리 검증은 끝났고, 두 프로세스가 멈추지 않고 실제 1배속으로 함께 돈다 (아래 "뒤 차가 기다리지 않으면", "늦은 궤적 따라잡기", "실시간: 활성 영역 줄이기"). 곡선도 된다 (아래 "곡선을 두 프로세스로": 무른 흙에서는 궤적을 100 Hz로). 다만 3 m/s, 한 방향 조건이다. 남은 핵심은 차가 만나는 경우와 시나리오에서 바로 돌리기다.
     - 운용에 꼭 필요한 일 (권하는 순서):
       1. ~~궤적 빈도 정하기~~ (2026-11-11, 아래 "궤적 빈도 정하기"): 운용 권장값은 100 Hz다. 직선도 25 Hz와 결과가 같고 실시간 여유도 충분하다. 코드 기본값은 예전 측정 명령이 그대로 재현되도록 25 Hz로 둔다. 남은 것: 단단한 흙 곡선의 끊김 후 몰려 옴을 100 Hz로 재기, 보내는 양을 줄이려면 속도를 위치에서 구하는 방법 (재지 않았다).
       2. ~~서로 궤적 받기~~ (2026-11-11, 아래 "서로 궤적 받기"): 차마다 같은 코드로 보내고 받는다. 어느 차가 먼저 지나가든 정답과 맞는다. 단 나중 차가 상대 자국에 닿기까지 여유가 지연 + GUARD 1 m를 지나는 시간 (이 조건 약 0.55초)보다 커야 한다. 남은 것: 차 셋 이상, 다른 각도, 먼 고스트 쉬기의 비용 효과.
       3. ~~서버에 궤적 저장 (늦게 붙기)~~ (2026-11-14, 아래 "늦게 붙기"): 맵 서버가 궤적을 저장하고, 늦게 붙은 차는 지난 궤적을 1배로 먼저 눌러 다짐을 만든 뒤 출발한다. 정답 범위 안에서 맞는다. 4배로 누르면 단단한 흙 지도가 0.4 cm 치우친다. 남은 것: 갈 길 근처만 누르기 (기다리는 시간 줄이기), 멈춘 차의 "서 있음" 알리기. 아래는 시작 전에 적은 설명이다.
          - **"늦게 붙기"의 뜻**: 다른 차가 이미 달리고 지나간 뒤에 새 차 (프로세스)가 맵 서버에 붙는 것이다. 예: 앞 차 프로세스가 먼저 달리며 자국을 내고, 30초 뒤 뒤 차 프로세스가 붙어 그 자리를 달린다.
          - **지금 안 되는 이유**: 붙는 순간 맵 서버는 지도 스냅샷 (지금의 흙 높이)을 준다. 자국 모양은 받지만, 서버가 궤적을 저장하지 않고 그 순간 붙어 있는 차에게만 넘기므로 앞 차 바퀴 궤적은 받지 못한다. 궤적이 없으면 고스트로 자기 흙을 다시 누를 수 없어 다짐 (흙이 눌려 단단해진 상태)이 빠진다. 높이만 넣고 다짐 없이 달리면 무른 흙에서 침하가 약 9.6 cm까지 틀어진다 (아래 "곡선과 속도 변화"의 B 높이만). 그래서 지금 시험은 앞 차가 출발 전에 뒤 차가 붙을 때까지 기다린다.
          - **하려는 것**: 맵 서버가 차마다 궤적을 저장해 두었다가, 늦게 붙은 차에게 지도 스냅샷과 함께 지난 궤적도 넘긴다. 늦게 붙은 차는 그 궤적을 고스트로 재생해 다짐까지 만든 뒤 출발한다. 그러면 앞 차가 기다리지 않아도 된다.
          - **정할 것**: 얼마나 저장할지 (100 Hz면 차 한 대 약 40 KB/s), 어떻게 넘길지 (붙을 때 한꺼번에 또는 필요한 구역만), 지난 궤적을 재생하는 데 걸리는 시간.
       4. ~~시뮬레이터 안의 Chrono를 지도에 연결~~ (2026-11-15, 아래 "시나리오에서 차 여러 대 돌리기"): 시나리오의 `vehicles` 목록에 적은 차마다 별도 Chrono 프로세스가 떠서 맵 서버로 자국과 궤적을 주고받는다 (시험에서 검증한 고스트 규칙 그대로). 렌더러에도 나온다. 남은 것: ~~로봇 시뮬레이터 실시간 맞추기~~ (2026-11-17, LiDAR 광선 계산을 고쳐 1.0배: 위 "지형 광선을 직접 계산"), ~~제동한 차가 옆으로 밀리는 원인~~ (2026-11-22, 브레이크 잠금), ~~로봇 LiDAR에 차 보이기~~ (2026-11-18), 실행 중에 차 넣기 (DIS). 같은 프로세스 Chrono (`chrono`, `chrono_link`)는 예전대로 `own`과 높이 넣기다.
     - 보여 주는 쪽: ~~차가 지나가는 동안 로봇 걷기~~ (2026-11-18, `scenarios/two_cars_walk.yaml`: 아래 "시나리오에서 차 여러 대 돌리기"의 "차가 지나가는 동안 로봇 걷기". 남은 것: ~~차가 로봇 진로에 있을 때 양보~~ (2026-11-18, `two_cars_yield`), ~~로봇 LiDAR에 차 보이기~~ 2026-11-18), ~~렌더러에 차 보이기~~ (2026-11-15, `vehicles` 차는 나온다), 렌더러 이름공간과 장면 합치기.
     - 규칙: 소유권 넘기기 (공유 영역의 `dig`와 어떻게 어울릴지도), 다짐 결과를 지도로 넘기기 (SCM을 고쳐 노드 상태를 넣으면 궤적과 고스트가 필요 없다: 아래 "왜 다짐 결과를 지도로 넘기지 않고 고스트를 쓰나"), 보내는 양 줄이기 (1 mm 기준이 적절한지 재지 않았다. 궤적은 25 Hz에 차 한 대 약 10 KB/s).
     - 문서: 설계 문서에 지연, 기다리지 않는 방식, 따라잡기, 실시간 결과 옮기기.
     - 구조: **러너 나누기** (2026-11-28 정함, 나중에): 지금 `sim/runner.py`는 로봇 시뮬레이터, 시나리오 진행자, 프로세스 지휘자, 판정자를 한 프로그램에 담았다. 참가자가 늘면 오케스트레이터, 로봇 시뮬레이터, 판정자로 나눈다 (위 "러너가 하는 일").
     - 원인을 아직 모르는 것: 단단한 흙의 지도 −0.04 cm 치우침 (곡선에서 출발 위치 5가지 모두 같게 보인다: 아래 "곡선을 두 프로세스로"), 단단한 흙 정상 조건에서 바퀴 높이 상한과 추가 침하 하한이 정답 범위를 약 0.05 cm 벗어나는 것 (옆 위치 차이는 정답 범위가 좁게 잡힌 탓으로 보인다: 아래 "실시간: 활성 영역 줄이기"), 단단한 흙의 0.04 cm 치우침 (500 Hz 궤적과 비교), 2초 끊김 뒤의 옆 위치 영향 (확정하지 못했다), 곡선과 속도 변화를 프로세스 사이에서, 활성 영역을 첫 스텝 뒤에 만들면 생기는 침하.
     - 미뤄 둔 것: 진흙 흡입력 항, RL 개선, Godot 한글 글꼴.
     - 이 PC 밖이 필요한 것: 실측 비교 (아래 "타당성 확인"). 지금 "정답"은 한 SCM의 계산이다.

     **지난 계획** (2026-10-26 기준. 1, 2번의 대부분은 위로 옮겼다):
     1. ~~받은 변경을 Chrono의 SCM에 높이로 넣기~~ (2026-10-31, 설계 8절 "SCM에 넣기"). 시뮬레이터 자신의 지형 이벤트도 SCM에 넣기는 남았다.
        **다짐 상태 넘기기: 가상 다짐으로 가기로** (2026-10-31, 아래 "HMMWV 두 대 기준 측정", "달리는 도중에 누르기": 지연 1 s, 25 Hz까지 정답과 같음).
        곡선과 속도 변화까지 25 Hz가 된다 (아래 "곡선과 속도 변화". 뒤에 무른 흙 곡선에서는 틀린 것으로 드러났다: 아래 "곡선을 두 프로세스로"). 비용도 쟀다 (아래 "유령 바퀴 비용"). 설계 문서 5.5에 결론을 옮겼다. 4단계 시제품 (Chrono 프로세스 둘이 맵 서버로 주고받기, 아래 "4단계 시제품")이 돈다. 로봇도 이 지도의 자국을 밟고, 자국 벽과 교차(90°, 45°, 20°) 시험도 했다 (아래). 다음: 멈추지 않고 달리기 (지금은 궤적이 늦으면 뒤 차가 물리를 멈춘다), 서로 궤적 받기, 차가 지나가는 동안 로봇 걷기, 서버에 궤적 저장 (늦게 붙기). 품이 작은 것: 단단한 흙의 0.04 cm 치우침 원인 찾기.
     2. **4단계: 물리 프로세스 여럿** (설계 8절 4단계): 예 HMMWV 두 대를 서로 다른 Chrono 프로세스로, 뒤 차량이 앞 차량 자국을 밟는다
        (MOP: 자국 위 침하, 자세, 단일 SCM 대비 침하 차이). 소유권 이양. 렌더러의 시뮬레이터별 이름공간과 장면 합치기 (설계 8절 3b 끝:
        지금 `/sim/scene_manifest`, `/tf`, `/sim/status`는 시뮬레이터 하나 전제).
     3. 아이디어로 남긴 것:
        - 위치 조건으로 재현하는 운용자 편집: 기록할 때 그 순간 로봇 위치를 같이 적고, 재현할 때 "로봇이 그 지점에서 몇 m 안에 오면
          넣는다"로 (지금은 받은 시각에 넣어 비트 동일, 대신 로봇 쪽을 바꾸면 편집이 의도와 다른 자리에 생길 수 있다).
        - 지도가 커지면: 스냅샷을 바뀐 타일만, 관심 영역 타일만 받기, 큰 응답을 나눠 보내기, 서버의 바탕 높이를 타일로 (설계 9절 첫 항목,
          지금 401 × 401에서 스냅샷 2.6 MB, 2001 × 2001에서 43.6 MB).
        - 서버 상태 주기 저장 (지금은 끝날 때와 요청할 때만), RViz 어댑터도 맵 클라이언트로, MuJoCo 안 무른 흙 발자국을 지도에
          (`soil_holes` 층, 5단계).
  4. **타당성 확인**: 지금 결과는 모두 단일 SCM과의 일관성이다. 실제 흙과 비교하려면 판 재하 시험이나 반복 주행 시험의 실측 자료와
     그에 맞춘 흙 매개변수가 필요하다. 자료를 구하는 것부터 정한다.
- **가상 다짐이란** (2026-10-31 정리, 아래 측정의 E, F): 뒤 차의 SCM에서 **고스트 바퀴 네 개**가 앞 차 궤적대로 먼저 지나가 다짐 효과를 만드는 것이다. 차 전체가 아니라 바퀴만 지나간다.
  **땅이 더 파이지는 않는다.** 고스트가 만드는 자국이 앞 차 자국 그 자체이기 때문이다.

  ```
  앞 차의 SCM:  평지 ──(앞 차가 지나감)──▶ 자국 -5 cm, 다져짐
  뒤 차의 SCM:  평지 ──(고스트가 같은 궤적으로 지나감)──▶ 자국 -5 cm, 다져짐 ──(뒤 차)──▶ -6 cm
  ```
  - 뒤 차의 SCM에는 앞 차 자국이 원래 없다. 고스트는 평평한 새 흙을 **처음으로** 누르므로 두 번 누르는 것이 아니다. 같은 궤적이라 모양도 같다 (궤적을 전부 쓰면 앞 차 자국과 차이 0.000 cm). 그 과정에서 흙이 다져진다.
  - **단, 높이를 먼저 넣고 고스트까지 지나가면 더 파인다** (이미 파인 자리를 또 누른다). 지금 맵 서버는 받은 변경의 높이를 SCM에 넣으므로, 그대로 고스트를 더하면 이 문제가 생길 수 있다. 4단계에서 정할 규칙:

    | 받는 쪽 | 높이 | 궤적 |
    |---|---|---|
    | Chrono (흙이 있는 쪽) | 쓰지 않음 (고스트가 만듦) | 씀 |
    | 로봇, 렌더러 (높이만 보는 쪽) | 씀 | 쓰지 않음 |

    뒤 차의 Chrono가 눌러 만든 높이를 다시 지도에 쓰면 같은 값이 겹치므로 그 처리도 정해야 한다 (지도 높이와 궤적을 맞추는 규약).
  - **예전 가상 다짐과 다른 점**: 처음 단독 시험은 높이를 이미 받은 상태를 전제로, 파인 만큼 다시 올려 넣고 눌렀다. 고스트 방식은 높이를 넣지 않고 평지에서 시작하므로 올려 넣을 필요가 없다.
  - **고스트의 성질**: 몸체가 없다 (차체, 엔진, 서스펜션 없이 바퀴 모양 원통 네 개만 기록된 위치로 옮긴다. 그래서 차 전체를 계산하는 것보다 빠르다: 약 0.66배 대 0.43배). 힘으로 누르지 않고 위치대로 눌러 같은 깊이까지 들어간다.
    물리에서만 있는 바퀴라 화면에는 나오지 않는다. 원통에 충돌 모양이 있어 뒤 차가 바짝 붙으면 닿을 수 있다 (이번 시험은 떨어져 있어 문제가 없었다. 바짝 따라갈 때는 확인이 필요하다).
- **왜 다짐 결과를 지도로 넘기지 않고 고스트를 쓰나** (2026-11-14 논의): 앞 차가 지나갈 때 다져진 결과 (높이 + 단단함)를 지도로 넘기는 것이 더 자연스럽다. 그러면 궤적을 따로 보낼 필요도 없고, 늦게 붙는 차도 지도 스냅샷만 받으면 된다. 처음에 이 길을 먼저 봤지만 Chrono SCM이 막는다.
  - SCM 노드는 높이 말고도 다짐 상태 (`sigma_yield`: 예전에 견딘 압력, `sinkage_plastic`: 소성 침하)를 가진다. 바깥에서 넣을 수 있는 것은 높이와 흙 성질 (전체 또는 위치마다 콜백)뿐이고, 노드 상태를 넣는 API는 찾지 못했다 ([`docs/map_server.md`](docs/map_server.md) 5.5, 9절).
  - 높이만 넣으면 그 노드는 새 흙이 된다. 뒤 차가 3.6 ~ 5.6배 더 가라앉고, 무른 흙에서 바퀴 높이가 −8.3 cm 틀어진다 (아래 "HMMWV 두 대 기준 측정"의 B 높이만).
  - "단단한 흙 콜백" (kphi ×25)으로 흉내 내는 우회도 시험했다. 실제 다진 흙은 예전에 견딘 압력보다 세게 누르면 다시 가라앉지만, 콜백으로 만든 흙은 하중과 상관없이 단단하다. 그래서 하중마다 맞는 배수가 달라 쓰지 않았다.
  - 고스트도 결국 "앞 차가 지나갈 때의 다짐 효과"를 넣는 방법이다. 다짐 상태를 넘길 수 없으니, 받는 쪽 SCM이 앞 차 바퀴 움직임을 다시 겪어 **자기 안에서 다짐 상태를 만들게** 한다. 그 움직임을 알려 주려고 궤적을 보낸다. 전송량은 오히려 작다 (25 Hz에 차 한 대 약 10 KB/s, 100 Hz에 약 40 KB/s).
  - 다짐 결과를 넘기는 길: Chrono SCM C++를 고쳐 노드 상태를 넣는 함수를 더하면, 지도에 높이와 `sinkage_plastic`, `sigma_yield`를 실어 넘길 수 있다.

    | | 좋은 점 | 나쁜 점 |
    |---|---|---|
    | 노드 상태 넘기기 (SCM 고치기) | 궤적, 고스트, 늦게 붙기 처리가 필요 없다. 고스트 계산 비용도 없다 | Chrono를 고쳐 다시 빌드해야 한다. 넘기는 값이 SCM 전용이라 다른 흙 모델은 해석하지 못한다 |
    | 고스트 (지금) | Chrono를 그대로 쓴다. 정답과 맞는 것을 확인했다 | 궤적 전송, 고스트 비용, 늦게 붙기 처리가 필요하다 |

    지금 고스트를 쓰는 것은 SCM을 고치지 않으려는 선택이다. 방향은 노드 상태 넘기기가 더 깔끔하므로 후보로 남긴다 (위 "앞으로 할 일"의 규칙).
- **차가 둘일 때 전역 지도는 어떻게 바뀌나** (2026-10-31 설계, 아직 구현 안 함: 4단계에서 할 일): 어느 한쪽 SCM을 따라가지 않는다. **앞 차와 뒤 차가 각자 쓰고, 지도는 칸마다 더 낮은 값을 남긴다** (`dig` = min, 맵 서버에 이미 있는 규칙. 두 Chrono로 시험한 적은 없다).

  | 순서 | 일어난 일 | 쓰는 쪽 | 쓴 값 | 지도 |
  |---|---|---|---|---|
  | 처음 | | | | 0 cm |
  | 1 | 앞 차가 지나감 | 앞 차 SCM | −5 | **−5** |
  | 2 | 고스트가 지나감 | 뒤 차 SCM | −5 | −5 (같은 값) |
  | 3 | 뒤 차가 지나감 | 뒤 차 SCM | −6 | **−6** |

  도착 순서가 바뀌어도 더 낮은 값이 남으므로 결과가 같다. 그래서 두 프로세스의 시각을 맞출 필요가 없다.

  4단계에서 처리할 일:
  - **`own`을 `dig`로**: 지금 Chrono는 SCM 영역의 소유자(`own`)로 쓴다. 소유 영역은 쓴 값으로 덮어쓰고 소유자가 하나라는 전제라, Chrono가 둘이면 낮은 값이 높은 값으로 덮일 수 있다. 차들이 함께 다니는 영역을 공유 영역으로 바꾼다.
  - **앞 차 SCM도 뒤 차 자국을 알아야 한다**: 지도는 −6인데 앞 차 SCM은 −5다. 앞 차가 그 자리로 돌아올 수 있으면 뒤 차 궤적도 앞 차 쪽에서 재생한다 (모든 프로세스가 서로의 궤적을 재생). 고스트 비용이 차 수만큼 늘어나므로 자기 주변의 궤적만 재생한다.
  - **고스트 오차**: 25 Hz로 사이를 메운 고스트 자국은 앞 차 자국과 조금 다를 수 있다 (이 오차는 재지 않았다). min이 낮은 쪽을 남기므로 칸마다 그만큼 깊은 쪽으로 치우친다.
  - **같은 값 두 번 보내기**: 고스트가 만든 칸을 뒤 차가 다시 쓰면 낭비다. 지도보다 조금(예: 1 mm) 더 낮아진 칸만 보낸다.
  - **높아지는 변화**: min은 흙이 되튀어 높아지는 것을 표현하지 못한다. 측정에서 이런 변화는 작았다 (단단한 흙 콜백의 음수 침하 −0.30 cm는 원인을 모른다). 운용자의 둔덕·메우기는 `add`, `set`이라 그대로 된다.
  - **확인**: 끝난 지도의 높이가 한 SCM에서 두 대를 달린 정답과 얼마나 같은지 잰다.
- **`own`과 `dig`의 차이** (2026-10-31 정리): 둘 다 지도에 높이를 쓰는 방식이다. `own`은 쓴 값으로 덮어쓰고, `dig`는 더 낮을 때만 받아들인다.

  | | `own` (소유) | `dig` (파임) |
  |---|---|---|
  | 규칙 | 쓴 값으로 덮어씀 | 지금보다 낮을 때만 받아들임 (min) |
  | 쓸 수 있는 쪽 | 그 영역의 소유자 하나 | 누구나 |
  | 높아지는 변화 | 표현 가능 | 무시됨 |
  | 도착 순서 | 중요함 (늦게 온 값이 이김) | 상관없음 |
  | 지금 쓰는 곳 | Chrono SCM 영역 | 시나리오의 홈 이벤트, `sim.map_edit rut` |

  같은 칸에 −5와 −6이 올 때: −5 다음 −6이면 둘 다 −6이다. −6 다음 −5이면 `own`은 −5 (얕아짐), `dig`는 −6이다. (`add`, `set`은 운용자 편집이라 도착 순서대로 적용하고, 파임과 엇갈리면 rebase로 맞춘다.)
  - **`own`을 쓰는 이유**: SCM은 자기 영역을 혼자 계산하는 주인이라 그 값을 그대로 쓰는 것이 맞고 (높아지는 변화 포함), 소유자가 하나면 순서 문제가 없다. Chrono가 하나인 지금은 잘 맞는다.
  - **4단계에서 `dig`로 바꾸는 이유**: Chrono 둘이 같은 칸을 쓰면, `own`은 앞 차가 나중에 −5를 다시 보낼 때 지도가 −5로 되돌아가 뒤 차 자국이 사라진다. `dig`면 −6이 남는다.
  - **차가 지나간 자국에서는 `dig`가 더 사실적이다**: 흙은 눌리면 내려가고 대부분 돌아오지 않는다 (소성 변형). SCM도 소성 침하는 되돌리지 않고 작은 탄성 부분만 돌아온다. 실제 땅은 하나를 두 프로세스가 나눠 계산할 뿐이므로, 각자 아는 것 중 가장 많이 눌린 값이 실제 땅에 가깝다.
  - **`dig`가 사실과 다른 경우**:

    | 경우 | 실제 | `dig` |
    |---|---|---|
    | 자국 옆 흙이 밀려 올라옴 (둔덕) | 높아짐 | 무시됨 (지금 설정은 SCM 둔덕을 쓰지 않아 영향 없음. 켜면 지도에 안 들어간다) |
    | 탄성 되튐 | 조금 높아짐 | 무시됨 |
    | 흙이 무너져 자국이 메워짐 | 높아짐 | 무시됨 (SCM에 없는 현상. 필요하면 운용자의 `set`, `add`로) |
    | 고스트 오차로 약간 깊게 눌림 | 해당 없음 | 깊은 값이 남음 (계산에서 생기는 치우침. 4단계에서 크기를 잰다) |

  - **4단계의 방향**: 차들이 함께 다니는 영역은 `dig`로 한다. `own`은 없애지 않는다: 물리 엔진 하나가 어떤 영역을 혼자 맡을 때는 그대로 맞고 (지금의 단일 차량 시나리오), 그러면 기존 시나리오의 결과도 바뀌지 않는다. 둔덕처럼 높아지는 변화가 필요해지면 그 층을 따로 두는 방법을 그때 검토한다.
    설계 문서의 원래 안(공유 영역은 min, 소유 영역은 소유자)과 같다: 3c에서 Chrono를 소유자로 둔 것은 차가 하나일 때의 단순한 형태다.
- **HMMWV 두 대 기준 측정** (2026-10-31, `python conformance/probe_scm_two_hmmwv.py --mults --stride 1 2 5 --record build/scm_two_hmmwv.npz`, 약 9분, Chrono만):
  뒤 차가 앞 차 자국을 밟을 때, 자국을 어떻게 넘겨야 정답(한 SCM에서 두 대가 12 m 간격으로 달림)에 맞는지 쟀다. 직선, 3 m/s, 단단한 타이어, 뒤 차 중심 y −8 ~ 12 m 평균.

  | A와의 차이 | 단단한 흙 (kphi 5e6): 추가 침하 / 바퀴 높이 / 스로틀 | 무른 흙 (kphi 1e6): 추가 침하 / 바퀴 높이 / 스로틀 |
  |---|---|---|
  | **A 정답** (값) | 0.80 cm / 40.98 cm / 0.053 | 3.59 cm / 30.49 cm / 0.086 |
  | B 높이만 (넣은 노드는 새 흙) | +3.66 / −3.20 / +0.010 | +9.43 / −8.32 / +0.026 |
  | C 자국 무시 (평지) | +4.48 / +1.27 / +0.013 | +10.36 / +4.57 / +0.021 |
  | D 단단한 흙 콜백 ×8 (자국 칸 kphi) | −0.32 / +0.18 / −0.020 | −1.05 / +0.47 / −0.016 |
  | E 가상 다짐, 위치만 | +0.29 / −0.25 / −0.011 | +1.18 / −0.95 / −0.016 |
  | **E 가상 다짐, 위치 + 속도** | **−0.05 / +0.07 / +0.001** | **−0.03 / +0.04 / +0.000** |

  - **가상 다짐**: 앞 차 네 바퀴의 궤적(위치, 회전, 속도, 각속도)을 받아, 그 궤적대로 움직이는 유령 바퀴(타이어 크기 원통, 고정 몸체)로 새 SCM을 누른다. 하중이 아니라 위치로 누르므로
    차체 동역학이 필요 없다. 정답을 볼 필요도 없다. A의 추가 침하가 4 m 칸마다 달라지는 범위(0.67 ~ 0.88 cm, 3.43 ~ 3.72 cm) 안이라 이 측정으로는 정답과 구별되지 않는다.
  - **바퀴 속도가 핵심**: 위치만 주면 자국 모양은 같아도(차이 0.000 cm) 스로틀이 약 20 % 낮고 좌우 흔들림이 사라진다. SCM이 접촉점 속도로 미끄럼과 전단을 계산하기 때문이다.
  - **높이만 넘기면**: 뒤 차가 3.6 ~ 5.6배 더 가라앉고, 바퀴 높이 오차는 자국을 무시할 때보다 크다 (단단한 흙 −3.20 vs +1.27 cm, 무른 흙 −8.32 vs +4.57 cm).
  - **콜백을 고르지 않은 이유**: ×8은 높이는 맞지만 정답을 보고 고른 값이고, 스로틀이 약 20 ~ 38 % 낮다. 자국 깊이만으로 계산한 값은 단단한 흙에서 너무 딱딱했고 무른 흙에서는 뒤 차가
    자국 밖으로 92 cm 밀려났다 (옆 흔들림도 커진다). 값을 올릴수록 자국 벽까지 단단해져 튕기는 것으로 보이나 확인하지 않았다. ×16 이상의 음수 침하도 원인을 모른다.
  - **정답의 좌우 흔들림**: A의 뒤 차는 자국 안에서 좌우로 흔들린다 (단단한 흙 최대 7 cm, 무른 흙 ±12 cm). 앞 차 자국의 가운데는 +0.4 cm로 치우치지 않았고, 흙 상태를 맞추면 재현된다
    (E 5.7 cm, A 5.6 cm). 측정 오류가 아니라 시뮬레이션의 움직임이어서, 재는 구간을 넓게 평균한다.
  - **미리 누를 때의 비용**: 궤적은 초당 26,000개 값(약 200 KB/s). 11.6 s 달린 길을 다시 누르는 데 약 20 s. 궤적을 건너뛰어 누르는 횟수까지 줄이면 단단한 흙은 괜찮지만
    (1/2, 1/5에서 침하 차이 +0.04, −0.14 cm) 무른 흙은 깨진다 (1/2에서 뒤 차가 60 cm 벗어남, 1/5에서 26 cm). 아래 "달리는 도중에 누르기"가 이 문제를 풀었다.
  - **한계**: 타이어 모양과 흙 값을 정확히 아는 경우다. 타이어 변형·트레드는 없다. 직선 한 조건, 경우마다 한 번.
    SCM은 첫 스텝 뒤에 만든 차를 제대로 처리하지 못해(땅에 묻힘) 유령 바퀴와 차를 처음에 함께 만들었다 (원인은 확인하지 않았다).
- **달리는 도중에 누르기** (2026-10-31, 같은 시험의 F, `python conformance/probe_scm_two_hmmwv.py --mults --stride 1`, 약 12분):
  위 E는 뒤 차를 세워 두고 미리 눌렀다. 실제 상황은 뒤 차가 달리는 동안 앞 차 궤적이 조금씩 늦게 도착하는 것이다. 그래서 유령 바퀴가 궤적을 지연을 두고 함께 따라가고, 궤적은 낮은 빈도로만
  보내고 받는 쪽이 사이를 메운다 (위치 선형, 회전 nlerp, 속도 선형). 매 스텝 누르므로 줄어드는 것은 전송량이다.

  | A와의 차이 | 단단한 흙: 추가 침하 / 바퀴 높이 (cm), 옆 벗어남 (값, cm) | 무른 흙: 추가 침하 / 바퀴 높이 (cm), 옆 벗어남 (값, cm) |
  |---|---|---|
  | **A 정답** (값) | 0.80 / 40.98, 3.7 | 3.59 / 30.49, 5.6 |
  | B 높이만 | +3.66 / −3.20, 1.5 | +9.43 / −8.32, 1.6 |
  | F 지연 0 s, 500 Hz | +0.01 / −0.00, 3.6 | −0.07 / +0.01, 5.8 |
  | F 지연 0.2 s, 500 Hz | −0.01 / +0.01, 3.8 | −0.06 / +0.01, 5.8 |
  | F 지연 1 s, 500 Hz | +0.02 / −0.02, 3.3 | −0.07 / +0.01, 5.8 |
  | F 지연 0.2 s, 100 Hz | +0.00 / −0.00, 3.7 | −0.07 / +0.02, 6.0 |
  | F 지연 0.2 s, 50 Hz | −0.02 / +0.03, 4.4 | −0.05 / +0.01, 5.6 |
  | **F 지연 0.2 s, 25 Hz** | **−0.01 / +0.02**, 4.2 | **−0.06 / +0.01**, 5.7 |

  스로틀 차이는 모든 F에서 0.001 이하다.
  - **의미**: 다른 프로세스의 차량 자국을 다짐 상태까지 넘길 길이 현실적인 조건에서 확인됐다. 미리 누를 필요가 없고, 이 시험의 간격(12 m, 4 s) 안에서 지연 1 s까지 차이가 없으며, 전송량이 25 Hz에서 약 10 KB/s(원본 값,
    차 한 대)로 1/20이 되어 맵 서버로 보낼 만하다. 넘기는 것은 높이나 흙 상태가 아니라 **"바퀴가 어떻게 지나갔는가"**이고, 받는 쪽 SCM이 자기 흙 상태를 스스로 만든다.
  - **미리 누를 때 깨지던 이유가 풀렸다**: 그때는 궤적을 건너뛰어 누르는 횟수까지 줄었다. 사이를 메워 매 스텝 누르면 무른 흙도 25 Hz까지 맞는다.
  - **비용**: 시뮬레이션 빠르기 (실시간 대비) 뒤 차만 0.93 ~ 0.96배, **뒤 차 + 유령 바퀴 약 0.58배**, 두 대를 직접 계산(A) 0.41 ~ 0.44배. 유령이 Chrono를 약 40 % 느리게 한다. 직접 계산보다는 빠르지만
    이 PC에서 실시간은 어렵다. 파이썬으로 바퀴를 옮기는 비용과 SCM 계산 중 어느 쪽이 큰지는 나눠 재지 않았다.
  - **한계**: 늦게 붙어 밀린 궤적을 어떻게 누를지는 정하지 않았다. 같은 프로세스 안의 시험이고, 궤적을 프로세스 사이로 실제로 보내지는 않았다. 타이어와 흙 값을 아는 경우이고 경우마다 한 번이다.
    곡선과 속도 변화는 아래.
- **곡선과 속도 변화** (2026-10-31, `python conformance/probe_scm_two_hmmwv.py --routes straight curve speed --record build/scm_two_hmmwv_routes.npz`, 약 35분):
  **25 Hz는 직선, 곡선, 속도 변화에서 모두 쓸 수 있다. 무른 흙 + 속도 변화는 결과가 두 갈래로 나뉘어 범위로 비교해야 한다.** (정정 2026-11-03: 무른 흙 곡선에서는 틀렸다. 출발 위치를 바꿔 같은 출발끼리 비교하면 25 Hz가 크게 벗어나고 100 Hz가 필요하다. 아래 "곡선을 두 프로세스로". 이 표는 출발 위치 하나의 평균 지표라 그것을 놓쳤다.) 곡선은 S자 (진폭 1 m, 파장 16 m, 옆 가속도 약 1.4 m/s²),
  속도 변화는 직선에서 3 -> 1 -> 4 m/s. F는 지연 0.2 s.

  | A와의 차이 | A 추가 침하 (값, cm) | B 높이만 | F 25 Hz | F 10 Hz | F 25 Hz 바퀴 높이 / 스로틀 |
  |---|---|---|---|---|---|
  | 직선, 단단한 흙 | 0.75 | +3.87 | +0.02 | +0.03 | −0.01 cm / −0.000 |
  | 직선, 무른 흙 | 3.53 | +9.55 | +0.06 | +0.05 | −0.01 cm / +0.000 |
  | 곡선, 단단한 흙 | 0.85 | +2.68 | −0.00 | −0.00 | −0.00 cm / −0.000 |
  | 곡선, 무른 흙 | 2.97 | +1.82 | +0.01 | **−0.54** | −0.14 cm / +0.000 |
  | 속도 변화, 단단한 흙 | 0.83 | +3.83 | −0.04 | −0.07 | +0.04 cm / +0.001 |
  | 속도 변화, 무른 흙 | 아래 범위 표 | | | | |

  - **빈도**: 10 Hz는 곡선 + 무른 흙에서 깨진다 (옆 벗어남 40 -> 50 cm). 그래서 25 Hz를 하한으로 본다 (이것도 A 한 번과의 비교다). 속도 변화 + 단단한 흙은 10 Hz까지 차이가 작다 (추가 침하 ±0.08 cm, 스로틀 ±0.002).
  - **시험 실수를 고쳤다**: 처음에는 속도 변화에서 스로틀이 낮고 차 속도가 어긋나, 원인을 찾았다. 흙이 아니라 **느려진 앞 차를 뒤 차가 따라잡아 두 차가 부딪힌 것**이었다 (중심 거리 3.80 m, 2.07 m, 차 길이 약 4.6 m).
    A에만 앞 차 몸체가 있으니 F와 어긋날 수밖에 없었다. y ≈ −8 m까지 A와 F가 같고 그 직후 갈리는 것에서 찾았다. 이제 이 길에서는 뒤 차를 8 s 세워 뒀다 출발시키고 앞 차가 더 멀리 선다 (최소 거리 12.0 m, 6.1 m).
    고친 뒤 스로틀과 속도의 차이는 사라졌다. 직선도 나중에 재 보니 측정이 끝날 때 앞 차가 y ≈ 19 m에 서 있어 최소 거리가 4.1 m였다 (뒤 차 기록은 y = 12 m에서 끝나지만 그 뒤 닿았을 수 있다). 값 변화는 작다 (추가 침하 0.75 -> 0.78 cm). 곡선은 재지 않았다. 아래 시제품은 앞 차를 더 멀리 세운다.
  - **속도 변화에서 출발 위치만 ±0.2 m 바꿔 5번씩**:

    | | 추가 침하 (cm) | 바퀴 높이 (cm) | 스로틀 | 평균 속도 (m/s) | 옆 벗어남 (cm) |
    |---|---|---|---|---|---|
    | 단단한 흙 A | 0.80 ~ 0.85 | 40.75 ~ 40.81 | 0.062 ~ 0.064 | 1.71 ~ 1.72 | 1.8 ~ 2.8 |
    | 단단한 흙 F 25 Hz | 0.78 ~ 0.86 | 40.70 ~ 40.82 | 0.063 ~ 0.067 | 1.71 ~ 1.72 | 1.8 ~ 3.1 |
    | 무른 흙 A | 0.77 ~ 3.54 | 29.09 ~ 34.01 | 0.133 ~ 0.219 | 1.02 ~ 1.42 | 3.3 ~ 55.3 |
    | 무른 흙 F 25 Hz | 0.89 ~ 3.52 | 29.07 ~ 33.64 | 0.130 ~ 0.212 | 1.06 ~ 1.43 | 3.2 ~ 48.7 |

  - **무른 흙은 두 갈래로 나뉜다**: 자국 안에 머묾 (추가 침하 약 3.5 cm, 바퀴 높이 약 29 cm, 옆 벗어남 약 3 cm, 약 1.4 m/s)과 자국을 타고 나옴 (약 0.8 cm, 약 34 cm, 약 50 cm, 약 1.05 m/s). 출발 위치가 10 cm만 달라도 갈래가
    바뀌고, A와 F 모두 두 갈래를 보인다 (간격 12.0, 12.1, 12.2 m에서 A와 F가 같은 쪽, 11.8, 11.9 m에서 다른 쪽). 그래서 이 조건은 한 번의 비교로 판단할 수 없다. 빈도별 한 번씩의 비교에서 25 Hz만 맞고 500 Hz가 어긋난 것도
    갈래가 달라서로 보이고, 이 조건에서 10 Hz가 괜찮은지는 말할 수 없다 (5번씩 돌린 것은 25 Hz뿐이다).
  - **주의**: 민감도는 속도 변화만 쟀다. 직선과 곡선의 "정답과 구별되지 않음"은 A 한 번과의 비교다. 길을 8 m 늘리는 코드 변경만으로 직선 A가 조금 달라졌다 (옆 벗어남 3.7 -> 5.2 cm, 추가 침하 0.80 -> 0.75 cm).
- **유령 바퀴 비용** (2026-10-31, 직선 6 s 분량, 단단한 흙, F 25 Hz): 뒤 차만 5.92 s (1.01배), 유령 포함 9.91 s (0.61배). 늘어난 4 s 가운데 파이썬(궤적 보간 0.09 s, 바퀴 옮기기 0.16 s)은 약 6 %이고,
  나머지는 물리 스텝 안이다 (SCM 계산과 충돌 검사를 더 나눠 재지는 않았다). 그래서 C++로 옮겨도 크게 나아지지 않는다.
  - 유령의 활성 영역을 1.4 × 0.8 m에서 1.1 × 0.4 m로 줄이면 전체 실행 빠르기가 단단한 흙 0.57 -> 0.66배, 무른 흙 0.56 -> 0.64배가 되고, A와의 차이는 표시 자리까지 같다 (직선만 확인. 곡선은 안 봤고 코드에는 아직 넣지 않았다).
  - 줄인 뒤에도 약 2.7 s가 남는다. 유령의 칸 수(약 700)는 차(약 6,000)보다 훨씬 적어 칸 수에 비례하는 비용으로는 설명되지 않는다.
  - 이 PC에서 실시간은 여전히 어렵다 (두 대를 직접 계산하면 약 0.43배. 뒤에 활성 영역을 바퀴별로 줄여 해결했다: 아래 "실시간: 활성 영역 줄이기"). 시뮬레이터는 Chrono가 뒤처지면 기다리므로(`chrono_hold`) 시험 결과에는 영향이 없고 전체가 느려질 뿐이다.
- **4단계 시제품: Chrono 프로세스 둘** (2026-11-01, `python conformance/probe_two_chrono.py --spread 11.8 11.9 12.0 12.1 12.2`, mj_ros, 약 10분. 시뮬레이터 없이 맵 서버와 Chrono만, 직선, 25 Hz, 지연 0.2 s):
  **뒤 차가 앞 차 자국을 프로세스 사이에서 정답의 범위 안으로 밟는다.** 실행을 반복해도 비트 단위로 같고 (앞 차, 궤적 361개, 뒤 차 기록), 앞 차와 뒤 차의 해시 불일치는 확인한 실행에서 0이다.

  ```
  앞 차 프로세스 ── dig(자국), traj(바퀴 궤적) ──▶ 맵 서버 ──▶ 뒤 차 프로세스 (고스트 재생 + 뒤 차 주행) ── dig ──▶ 맵 서버
  ```
  - **"두 프로세스"의 뜻**: 차 한 대가 프로세스 하나다. 실제로는 프로세스 셋 (앞 차, 뒤 차, 맵 서버)이 함께 돌고, "두 프로세스"는 Chrono 물리를 계산하는 차 둘을 가리킨다.
    - 앞 차 프로세스: 자기 SCM 흙 위에서 앞 차만 달린다. 바뀐 흙 높이를 지도에 쓰고, 네 바퀴의 궤적 (위치, 자세, 속도)을 맵 서버를 거쳐 보낸다.
    - 뒤 차 프로세스: 자기 SCM 흙 위에서 뒤 차만 달린다. 받은 앞 차 궤적을 고스트 바퀴로 재생해 자기 흙을 눌러 앞 차 자국을 만들고, 그 위를 달린다.
    - 맵 서버: 두 차가 쓴 높이를 합쳐 지도를 만들고 궤적을 전달한다.
    - 비교 기준인 **정답**은 이와 달리 한 프로세스의 한 SCM 흙 위에서 두 차를 함께 달린 결과다.
  - 새 메시지 `traj` (`RemoteMap.send_traj`): 지도를 바꾸지 않고 서버 번호만 받아 전달한다. Chrono 프로세스는 TCP로 붙는다. 소유자 없이 공유 영역에 `dig`로 쓴다. 뒤 차의 SCM에는 높이를 넣지 않고 (고스트가 만든다), 지도보다 1 mm 넘게 낮아진 칸만 보낸다.

  - **지도에 무엇을 보내나**: 두 차가 같은 칸에 쓰면 지도는 더 낮은 값을 남긴다 (`dig` = min). 앞 차는 SCM에서 높이가 바뀐 칸을 전부 보낸다 (자국이 지도에 아직 없으니 기준이 없다). 뒤 차는 0.2초(100스텝)마다 바뀐 칸 중 **지도보다 1 mm 넘게 낮은 칸만** 보낸다 (`THRESH`). 고스트가 만든 자국은 앞 차가 이미 썼기 때문이다.

    ```
    SCM 높이 < 지도 높이 - 1 mm  이면 -> 그 칸의 SCM 높이를 dig로 보낸다
    ```

    | 지도가 −5.30 cm일 때 뒤 차 SCM 높이 | 지도와 차이 | 보내는가 |
    |---|---|---|
    | −5.32 cm | 0.2 mm 낮음 | 안 보냄 |
    | −6.05 cm | 7.5 mm 낮음 | **보냄**, 지도는 −6.05 cm가 됨 |
    | −5.00 cm | 3 mm 높음 | 안 보냄 |

    - 위 숫자는 설명용 예시다. 기준은 **1 mm**이고, 뒤 차가 실제로 더 판 깊이(추가 침하 평균)는 단단한 흙 약 0.8 cm, 무른 흙 약 3.6 cm다. 기준을 1 cm로 올리면 단단한 흙에서 뒤 차가 더 판 칸 대부분이 지도에 안 올라간다. 1 mm가 최적인지는 재지 않았다.
    - 비교 대상은 뒤 차의 이전 높이가 아니라 **지도의 현재 높이**다. 보내는 값도 "더 판 양"이 아니라 **SCM 높이 자체**다.
    - 그래서 지도는 뒤 차 SCM보다 최대 1 mm 높을 수 있다. SCM이 지도보다 높은 칸은 지도가 그대로다.

  - **지도는 덮어쓰지 않고 min을 한다**: 서버는 `dig`를 받으면 칸마다 `D = min(D, 보낸 값)`을 계산한다 (물리 높이는 바탕과 합친 `min(E, D)`. 시제품은 바탕이 평평해 파인 칸의 높이가 `D`와 같다). 뒤 차는 지도보다 낮은 값만 보내니 보통은 덮어쓴 것과 결과가 같다. 차이는 뒤 차의 지도 사본이 잠깐 옛날 값일 때 난다.

    | 순서 | 일 | 서버 지도 |
    |---|---|---|
    | 1 | 뒤 차 사본은 −5.30. −6.05가 더 낮으니 보내기로 함 | −5.30 |
    | 2 | 앞 차의 −6.50이 먼저 서버에 도착 | −6.50 |
    | 3 | 뒤 차의 −6.05가 서버에 도착 | min -> −6.50 (덮어쓰면 −6.05로 얕아진다) |

    1 mm 기준은 뒤 차 쪽에서 보낼 양을 줄이는 장치이고, min은 서버 쪽에서 두 차의 값을 합치는 규칙이다. 그래서 어느 메시지가 먼저 도착하든 칸의 최종 값은 같다.

  | 뒤 차 값 (출발 위치 5가지의 범위) | 단단한 흙: 정답 A | 두 프로세스 | 무른 흙: 정답 A | 두 프로세스 |
  |---|---|---|---|---|
  | 추가 침하 (cm) | 0.75 ~ 0.82 | 0.78 ~ 0.80 | 3.55 ~ 3.64 | 3.55 ~ 3.64 |
  | 끝 자국 깊이 (cm) | 6.02 ~ 6.08 | 6.05 ~ 6.07 | 17.56 ~ 17.64 | 17.56 ~ 17.65 |
  | 바퀴 높이 (cm) | 40.98 ~ 41.02 | 40.98 ~ 41.01 | 30.50 ~ 30.52 | 30.51 ~ 30.51 |
  | 스로틀 | 0.053 ~ 0.054 | 0.054 | 0.086 ~ 0.087 | 0.086 ~ 0.087 |
  | 옆 벗어남 (cm) | 3.8 ~ 5.2 | 3.7 ~ 4.3 | 5.6 ~ 5.7 | 5.6 ~ 5.7 |

  | 끝난 지도의 칸별 차이 | 단단한 흙: \|평균\| / 평균 / 궤적 차이 (cm) | 무른 흙: \|평균\| / 평균 / 궤적 차이 (cm) |
  |---|---|---|
  | 정답끼리 (10쌍) | 0.17 ~ 0.70 / −0.15 ~ +0.04 / 0.6 ~ 2.8 | 0.27 ~ 1.09 / −0.02 ~ +0.03 / 0.3 ~ 2.1 |
  | **지도 − 정답 (5쌍)** | **0.36 ~ 0.88 / −0.14 ~ −0.00 / 1.5 ~ 5.8** | **0.21 ~ 0.71 / −0.03 ~ −0.02 / 0.3 ~ 1.3** |

  - **칸별 차이는 자국 위치 때문이다**: 칸별 |평균|과 뒤 차 옆 궤적 차이의 상관이 +0.89, +0.99다. 뒤 차는 자국 안에서 좌우로 흔들려, 출발이 조금만 달라도 정답끼리 칸별로 이만큼 다르다. 그래서 칸마다 완전히 같기를 기대할 수 없고 범위로 본다.
  - **판정**: 무른 흙은 거의 범위 안이다 (평균 −0.026 cm가 하한 −0.023 cm를 살짝 넘음). 단단한 흙은 평균은 범위 안이지만 5쌍 중 3쌍의 칸별 |평균|(0.81 ~ 0.88 cm)이 정답끼리의 최대(0.70 cm)를 조금 넘고, 궤적 차이도 더 크다. 이유는 모른다 (25 Hz 고스트 자국 벽의 작은 차이일 수 있다. 500 Hz와 비교하면 가릴 수 있다).
  - **시제품에서 잡은 버그**: 뒤 차가 붙기 전에 앞 차가 보낸 궤적을 못 받았는데, 프레임 번호를 무시하고 받은 순서대로 재생했다. 고스트가 더 늦게 돌고 자국 앞부분이 눌리지 않았으며, 받은 개수가 실행마다 달라 결과도 달랐다. 앞 차가 뒤 차를 기다리게 하고, 빠진 프레임이 있으면 오류로 멈추게 했다.
  - **이 버그가 알려 준 것**: 늦게 붙는 물리 프로세스는 지금 방식으로 처리할 수 없다. 궤적은 스냅샷에 들어가지 않으니 붙기 전의 궤적을 받을 길이 없다. 지금은 앞 차가 기다려서 피했고, 실제로는 서버가 궤적을 저장했다가 주어야 한다.
  - **비용**: 앞 차 프로세스 약 0.86배, 뒤 차 프로세스 약 0.50배 (고스트 포함, 활성 영역을 줄이기 전).
  - **시작 맞추기**: 뒤 차가 지도를 다 받은 뒤 준비 신호(빈 `traj`)를 보내고, 앞 차는 그것을 본 뒤 출발한다. 그래서 `보냄`에서 뒤 차의 `traj`는 1이다.
  - **아직 안 한 것**: 앞 차가 뒤 차 궤적을 받기 (한쪽 방향만), 곡선과 속도 변화를 프로세스 사이에서, 궤적 메시지 규약 문서화 (설계 문서에도 아직 안 적었다), 렌더러 이름공간.
- **로봇이 차 두 대의 자국을 밟기** (2026-11-01, `python conformance/probe_two_chrono.py --robot scenarios/two_cars_crossing.yaml --kphi 5e6`, mj_ros, 약 2 ~ 3분. 무른 흙은 `--kphi 1e6`):

  ```
  앞 차 프로세스 ──▶ 맵 서버 ──▶ 뒤 차 프로세스 (궤적으로 고스트 재생)
  뒤 차 프로세스 ──▶ 맵 서버 ──▶ 시뮬레이터의 로봇 (높이만)
  ```
  - 시뮬레이터에는 Chrono가 없다. 차 프로세스는 관찰자로 붙어 서버의 격자를 받고, 지도 x = 3 m를 지나며 지도 밖 칸은 보내지 않는다. 로봇은 궤적을 쌓지 않고 높이만 쓴다 (`keep_traj`). 로봇은 차가 다 지나간 뒤 t = 25 s에 출발한다 (로봇 길의 마지막 변경은 t = 14 ~ 15 s).

  | 흙 | 지도 | 끝 x (m) | 끝 y (m) | 몸통 최저 (m) | 옆 기울기 최대 (°) | 앞뒤 기울기 최대 (°) |
  |---|---|---|---|---|---|---|
  | 단단한 흙 | 두 프로세스 | 5.84 | 0.17 | 0.235 | 5.8 | 3.9 |
  | 단단한 흙 | 정답 (한 SCM) | 5.85 | 0.06 | 0.234 | 5.4 | 4.0 |
  | 무른 흙 | 두 프로세스 | **2.18** | 0.50 | **0.082** | 43.5 | 21.5 |
  | 무른 흙 | 정답 (한 SCM) | **2.09** | −0.41 | **0.135** | 60.9 | 41.7 |
  | (참고) | 자국 없음 | 5.86 | 0.13 | 0.256 | 5.7 | 3.5 |

  - **단단한 흙은 건너간다.** 몸통 최저가 자국 없을 때보다 2 cm 낮아 자국을 실제로 밟았고, 정답 지도와 거의 같다. **무른 흙(자국 약 17.6 cm)은 첫 자국에서 넘어진다.** 정답 지도에서도 똑같이 넘어지니 지도 전달 때문이 아니다. 넘어진 뒤의 값 차이는 지도 차이로 볼 수 없다.
  - 끝난 지도 - 정답의 칸별 |평균|은 단단한 흙 0.29 cm, 무른 흙 0.16 cm다. 해시 불일치 0. `scenario_replay.yaml`을 차 없이 다시 돌리면 로봇 위치가 비트 단위로 같다.
  - **한계**: 각 조건 1회다. 차가 먼저 지나가고 로봇은 나중이라, 차가 로봇 옆을 지나는 동안 걷기와 양보는 시험하지 않았다. 시뮬레이터가 차를 기다리지 않아 출발 시각은 차 속도를 보고 넉넉히 잡았다. `--godot`은 넣었지만 돌려 보지 않았다 (차는 화면에 안 나오고 자국과 로봇만 보일 것이다).

- **자국 벽 시험: 뒤 차를 옆으로 옮기기** (2026-11-01, `python conformance/probe_two_chrono.py --spread 11.8 11.9 12.0 12.1 12.2 --rear-x 0.1 0.2 0.3`, 약 30분. 조건 하나는 `--rear-x 0.1 --kphi 1e6`로 약 5분):
  앞의 시험에서 뒤 차는 거의 자국 안에서 달렸다. 뒤 차는 앞 차 궤적이 아니라 미리 정한 길을 따라 스스로 운전하므로 어긋날 수 있는데, 크게 어긋나 바퀴가 자국 벽에 걸릴 때도 고스트가 만든 벽이 정답처럼 차를 미는지 쟀다. 타이어 폭은 25.4 cm다. **차의 움직임은 정답과 거의 같다.** 고스트는 뒤 차가 어디로 가든 앞 차가 지나간 자리를 누르고, 벽과 새 흙을 어떻게 밟는지는 SCM이 계산한다.

  | 흙 | 옮긴 거리 | 평균 옆 위치: 정답 (cm) | 두 프로세스 (cm) | 구간 끝: 정답 (cm) | 두 프로세스 (cm) | 조향 RMS: 정답 | 두 프로세스 |
  |---|---|---|---|---|---|---|---|
  | 단단함 | 10 cm | 13.2 ~ 13.4 | 13.4 | 14.3 | 14.2 ~ 14.3 | 0.032 ~ 0.033 | 0.032 |
  | 단단함 | 20 cm | 21.3 ~ 21.4 | 21.3 ~ 21.4 | 21.8 | 21.8 | 0.012 | 0.012 |
  | 단단함 | 30 cm | 30.3 | 30.3 | 30.3 | 30.3 | 0.001 | 0.001 |
  | 무름 | 10 cm | 50.7 ~ 52.8 | 50.0 ~ 52.1 | **84.8 ~ 94.2** | **77.9 ~ 91.5** | 0.59 ~ 0.60 | 0.58 ~ 0.60 |
  | 무름 | 20 cm | 25.5 | 25.5 | 25.6 | 25.6 | 0.040 | 0.040 |
  | 무름 | 30 cm | 30.6 ~ 30.7 | 30.6 ~ 30.7 | 30.0 ~ 30.1 | 30.0 ~ 30.1 | 0.010 | 0.010 |

  | 끝난 지도의 칸별 차이 (cm) | 정답끼리: \|평균\| | 지도−정답: \|평균\| | 정답끼리: 평균 | 지도−정답: 평균 |
  |---|---|---|---|---|
  | 단단함 10 cm | 0.028 ~ 0.085 | **0.119 ~ 0.143** | −0.020 ~ +0.025 | **−0.075 ~ −0.044** |
  | 단단함 20 cm | 0.036 ~ 0.054 | **0.067 ~ 0.072** | −0.002 ~ +0.004 | **−0.049 ~ −0.043** |
  | 단단함 30 cm | 0.026 ~ 0.036 | **0.052 ~ 0.061** | −0.001 ~ +0.001 | **−0.040 ~ −0.038** |
  | 무름 10 cm | 0.689 ~ 1.966 | 0.609 ~ 1.149 | −0.070 ~ +0.066 | −0.047 ~ +0.002 |
  | 무름 20 cm | 0.049 ~ 0.081 | 0.034 ~ 0.058 | −0.003 ~ +0.001 | **−0.016 ~ −0.013** |
  | 무름 30 cm | 0.055 ~ 0.126 | 0.049 ~ 0.067 | −0.022 ~ +0.004 | −0.021 ~ −0.006 |

  (굵은 값은 정답끼리의 범위 밖)
  - **자국 벽이 차를 밀어낸다.** 옮긴 거리가 작을수록 영향이 크고 30 cm에서는 거의 사라진다. 무른 흙 10 cm에서는 10 cm 옮겼는데 구간 끝에서 80 ~ 90 cm 벗어나고 스로틀도 0.122로 는다 (옮기지 않으면 0.086). 고스트 방식도 이것을 똑같이 만든다. 칸별 차이도 궤적 차이를 따라간다 (상관 +0.99).
  - **남은 차이 1: 지도가 정답보다 조금 깊다.** 단단한 흙에서 평균 0.04 ~ 0.08 cm로 작지만 정답끼리의 범위 밖이고 방향이 늘 같다. 뒤 차가 자국 안에서 흔들리지 않아 드러났다. 고스트가 만든 자국이 앞 차 자국보다 조금 깊고 min이 그 낮은 값을 남기는 것일 수 있지만 추정이다 (재지 않았다).
  - **남은 차이 2: 단단한 흙 10 cm는 뒤 차 값도 범위가 겹치지 않는다.** 추가 침하 0.546 ~ 0.565 / 0.514 ~ 0.538 cm, 바퀴 높이 41.387 ~ 41.392 / 41.407 ~ 41.415 cm로, 약 0.03 cm 차이다.
  - **옮긴 뒤에는 `추가 침하`로 판단하지 않는다.** 줄마다 가장 깊은 칸의 변화라서, 뒤 차가 새 흙에 자기 자국을 내도 작게 나온다 (단단한 흙 30 cm에서 0.04 cm). 그래서 옆 위치와 조향을 본다.
  - **이 결과는 "고스트 방식이 정답(한 SCM)과 같다"는 뜻이지 "실제 차가 이렇게 움직인다"는 뜻이 아니다.** 80 ~ 90 cm 벗어남은 SCM 흙 모델과 이 시험의 약한 운전 제어(조향 게인 0.8, 전방 주시 5 m)가 함께 만든 결과일 수 있고, 실측과 비교하지 않았다.
  - **시험 범위**: 직선에서 한쪽 방향으로만 옮겼다. 곡선, 속도 변화, 비스듬히 자국을 가로지르기는 안 했다. 해시는 뒤 차만 검사했고 불일치 경고는 없었다.
- **교차 시험: 앞 차 자국을 90°로 건너기** (2026-11-01, `python conformance/probe_cross.py`, mj_ros, 약 7분. 흙 하나는 `--kphi 1e6`로 약 3 ~ 4분):
  따라가기와 달리 바퀴가 자국을 순간적으로 내려갔다 올라오므로, 평균이 아니라 **벽을 넘는 순간의 충격**을 본다. 앞 차는 y 방향, 교차 차량은 x 방향으로 3 m/s로 달리고, 앞 차가 지나간 지 약 2.5초 뒤 건넌다 (두 차 최소 거리 약 7 m). 넷을 비교한다: 정답 (한 SCM), 두 프로세스 (고스트), 높이만 (앞 차 끝 높이를 넣음), 자국 없음. **고스트 방식은 벽을 넘는 충격도 정답과 거의 같고, 높이만 넣으면 충격이 약 1.6 ~ 1.8배로 커진다.**

  | 흙 | 값 (x −6 ~ 6 m, 출발 위치 3가지) | 정답 (한 SCM) | 두 프로세스 | 높이만 | 자국 없음 |
  |---|---|---|---|---|---|
  | 단단함 | 수직 가속도 최대 (m/s²) | 2.30 ~ 2.33 | **2.31 ~ 2.32** | 4.19 ~ 4.24 | 0.08 ~ 0.09 |
  | 단단함 | 앞뒤 기울기 폭 (°) | 0.60 ~ 0.61 | **0.60 ~ 0.61** | 1.43 | 0.03 ~ 0.04 |
  | 단단함 | 속도 손실 (m/s) | 0.01 | **0.01** | 0.05 | 0.00 |
  | 무름 | 수직 가속도 최대 (m/s²) | 3.05 ~ 3.23 | **3.11 ~ 3.23** | 4.99 ~ 5.11 | 0.25 ~ 0.27 |
  | 무름 | 앞뒤 기울기 폭 (°) | 1.80 ~ 1.85 | **1.80 ~ 1.84** | 2.94 ~ 2.98 | 0.09 ~ 0.12 |
  | 무름 | 속도 손실 (m/s) | 0.05 | **0.05** | 0.08 | 0.00 ~ 0.01 |

  | 끝난 지도의 칸별 차이 (cm) | 정답끼리: \|평균\| | 지도−정답: \|평균\| | 정답끼리: 평균 | 지도−정답: 평균 |
  |---|---|---|---|---|
  | 단단함, 주변 | 0.040 ~ 0.046 | **0.057 ~ 0.068** | −0.003 ~ −0.000 | **−0.040 ~ −0.039** |
  | 단단함, 만나는 칸 | 0.035 ~ 0.038 | **0.053 ~ 0.067** | −0.004 ~ +0.005 | **−0.046 ~ −0.038** |
  | 무름, 주변 | 0.101 ~ 0.141 | 0.047 ~ 0.123 | −0.005 ~ +0.006 | **−0.017 ~ −0.005** |
  | 무름, 만나는 칸 | 0.099 ~ 0.204 | 0.048 ~ 0.094 | −0.027 ~ +0.023 | −0.017 ~ −0.003 |

  (굵은 값은 정답끼리의 범위 밖)
  - 수직 가속도는 50 ms 평균 뒤 미분한 값이다. 자국 없을 때보다 단단한 흙 약 26배, 무른 흙 약 12배 커서 방식의 차이를 가릴 수 있다. 90°에서는 벽이 차를 옆으로 밀지 않는다 (옆 기울기, 방향, 옆 위치의 차이는 0.1° 또는 1 cm 안팎이고 범위가 겹친다).
  - 단단한 흙에서 지도가 약 0.04 cm 깊은 치우침이 자국 벽 시험과 같은 크기와 방향으로 나온다. 원인은 모른다.
  - **한계**: 90°, 3 m/s, 출발 위치 3가지 (정답끼리 3쌍)의 짧은 확인이다. 궤적이 올 때까지 물리를 멈추므로 실시간으로 달릴 때의 지연은 반영되지 않는다. 해시는 교차 차량만 검사했다 (불일치 0). 정답도 Chrono SCM 계산이지 실측이 아니다.
- **교차 시험: 얕은 각도 45°, 20°** (2026-11-01, `python conformance/probe_cross.py --angle 45 20 --starts -24.2 -24.1 -24.0 -23.9 -23.8`, 약 30분. 조건 하나는 `--angle 20 --kphi 1e6`로 약 8분):
  얕을수록 벽을 타고 미끄러져 더 어려울 것이라 예상했는데 **틀렸다. 고스트 방식은 20°에서도 정답과 거의 같다.** 20° 무른 흙에서 벽이 차를 약 90 cm 밀어내는 큰 현상까지 재현한다. 반면 **높이만 넣으면 무른 흙에서 차가 정답과 반대쪽으로 나간다.** 같은 자국 높이라도 다짐이 없으면 차의 경로까지 달라진다. 재는 구간은 차의 진행 방향 기준 s −9 ~ 9 m다.

  | 흙 | 각도 | 값 | 정답 (한 SCM) | 두 프로세스 | 높이만 | 자국 없음 |
  |---|---|---|---|---|---|---|
  | 단단함 | 45° | 수직 가속도 최대 (m/s²) | 1.06 ~ 1.11 | **1.07 ~ 1.10** | 2.26 ~ 2.34 | 0.07 ~ 0.08 |
  | 단단함 | 45° | 옆 기울기 폭 (°) | 1.18 ~ 1.19 | **1.17 ~ 1.19** | 2.28 ~ 2.38 | 0.05 ~ 0.06 |
  | 단단함 | 45° | 옆 벗어남 최대 (cm) | 1.42 ~ 1.47 | **1.41 ~ 1.47** | 1.55 ~ 1.69 | 1.09 ~ 1.10 |
  | 단단함 | 20° | 수직 가속도 최대 (m/s²) | 0.67 ~ 0.74 | **0.66 ~ 0.73** | 1.86 ~ 2.37 | 0.21 ~ 0.35 |
  | 단단함 | 20° | 옆 기울기 폭 (°) | 0.98 ~ 1.03 | **0.98 ~ 1.04** | 2.46 ~ 2.50 | 0.05 ~ 0.10 |
  | 단단함 | 20° | 옆 벗어남 최대 (cm) | 1.51 ~ 1.75 | **1.62 ~ 1.75** | 5.97 ~ 6.40 | 0.09 ~ 0.14 |
  | 무름 | 45° | 수직 가속도 최대 (m/s²) | 2.00 ~ 2.19 | **2.03 ~ 2.23** | 2.58 ~ 2.93 | 0.20 ~ 0.25 |
  | 무름 | 45° | 방향 변화 최대 (°) | 8.91 ~ 9.35 | **8.49 ~ 9.11** | 7.16 ~ 7.46 | 0.10 ~ 0.11 |
  | 무름 | 45° | 옆 벗어남 최대 (cm) | 46.3 ~ 53.3 | **44.8 ~ 52.2** | 30.1 ~ 31.3 | 1.12 ~ 1.36 |
  | 무름 | 45° | 나갈 때 옆 위치 (cm) | −49.8 ~ −42.8 | **−49.6 ~ −38.6** | +22.1 ~ +28.6 | −1.09 ~ −1.03 |
  | 무름 | 20° | 수직 가속도 최대 (m/s²) | 2.55 ~ 2.61 | **2.50 ~ 2.71** | 3.54 ~ 4.17 | 0.14 ~ 0.20 |
  | 무름 | 20° | 방향 변화 최대 (°) | 10.5 ~ 12.7 | **11.6 ~ 12.5** | 12.6 ~ 14.9 | 0.09 ~ 0.10 |
  | 무름 | 20° | 옆 벗어남 최대 (cm) | 81.3 ~ 98.7 | **90.7 ~ 98.4** | 85.4 ~ 103.6 | 1.12 ~ 1.19 |
  | 무름 | 20° | 나갈 때 옆 위치 (cm) | −61.4 ~ −48.8 | **−54.8 ~ −46.2** | +0.5 ~ +31.7 | −1.03 ~ −0.98 |

  | 끝난 지도의 칸별 차이 (cm) | 정답끼리: \|평균\| | 지도−정답: \|평균\| | 정답끼리: 평균 | 지도−정답: 평균 |
  |---|---|---|---|---|
  | 45°, 단단함, 주변 | 0.032 ~ 0.058 | 0.048 ~ 0.059 | −0.003 ~ +0.005 | **−0.042 ~ −0.040** |
  | 45°, 단단함, 만나는 칸 | 0.030 ~ 0.083 | 0.055 ~ 0.066 | −0.013 ~ +0.026 | **−0.048 ~ −0.043** |
  | 45°, 무름, 주변 | 0.130 ~ 0.724 | **0.118 ~ 1.144** | −0.003 ~ +0.010 | **−0.022 ~ −0.014** |
  | 45°, 무름, 만나는 칸 | 0.072 ~ 0.355 | **0.088 ~ 0.488** | −0.034 ~ +0.007 | −0.032 ~ +0.024 |
  | 20°, 단단함, 주변 | 0.040 ~ 0.057 | **0.059 ~ 0.074** | −0.003 ~ +0.004 | **−0.042 ~ −0.039** |
  | 20°, 단단함, 만나는 칸 | 0.044 ~ 0.064 | **0.063 ~ 0.080** | −0.001 ~ +0.001 | **−0.047 ~ −0.043** |
  | 20°, 무름, 주변 | 0.729 ~ 2.301 | 0.814 ~ 1.564 | −0.031 ~ +0.112 | −0.027 ~ +0.098 |
  | 20°, 무름, 만나는 칸 | 0.371 ~ 1.469 | 0.430 ~ 0.593 | −0.101 ~ +0.152 | −0.066 ~ +0.084 |

  (지도 표의 굵은 값은 범위 일부가 정답끼리의 범위 밖)
  - **두 프로세스**: 표의 차 값이 모두 정답 범위와 겹친다. 표에 없는 앞뒤 기울기, 속도 손실, 조향도 겹친다. 높이만 넣으면 단단한 흙에서 충격이 약 2 ~ 3배 크다.
  - **남은 차이 1**: 단단한 흙의 약 0.04 cm 치우침이 각도와 상관없이 또 나온다. 만나는 칸도 주변과 크기가 거의 같아 교차 차량이 만든 차이는 아닐 수 있다. 원인은 재지 않았다.
  - **남은 차이 2**: 45° 무른 흙의 칸별 |평균| 최댓값이 정답끼리보다 크다 (주변 1.144 vs 0.724 cm). 차 값의 범위는 겹치므로 달린 자리가 어긋난 영향으로 보이지만, 상관을 계산하지 않아 추정이다.
  - **조건과 한계**: 해시 불일치는 교차 차량에서 모두 0, 두 차 최소 거리 9.4 ~ 10.0 m, 앞 차가 지난 지 약 2.5초 뒤 건넌다. 3 m/s에서 한쪽 방향으로만 건넜다. 궤적이 올 때까지 물리를 멈추므로 실시간 지연은 반영되지 않는다. 정답도 Chrono SCM 계산이라, 벽이 차를 90 cm 미는 현상이 실제 차와 같은지는 모르고, 이 시험의 약한 운전 제어도 영향을 줄 수 있다.
  - **결론**: 따라가기, 옆으로 옮기기, 90°, 45°, 20° 크로스까지 정답과 맞아 물리 쪽 검증은 일단락한다. 다음은 운용 쪽 문제다.
- **궤적이 얼마나 늦어도 되나** (2026-11-01, `python conformance/probe_two_chrono.py --spread 11.8 11.9 12.0 12.1 12.2 --delays 1 2 2.5 3 4`, 약 30분. 짧게는 `--spread 12.0 12.1 --delays 3 --kphi 5e6`로 약 3분. `--spread` 값은 두 개 이상):
  멈추지 않고 달리려면 궤적이 얼마나 늦어도 되는지 알아야 한다. 간격 12 m, 3 m/s에서 **2.5초까지는 결과가 그대로이고 3초부터 깨진다.** 여전히 시간을 맞춘 재생이다 (궤적이 없으면 뒤 차가 기다린다).

  | 지연 | 단단한 흙: 추가 침하 (cm) | 바퀴 높이 (cm) | 숨긴 고스트 | 무른 흙: 추가 침하 (cm) | 바퀴 높이 (cm) | 숨긴 고스트 |
  |---|---|---|---|---|---|---|
  | **정답** | 0.75 ~ 0.82 | 40.98 ~ 41.02 | | 3.55 ~ 3.64 | 30.50 ~ 30.52 | |
  | 1초 | 0.79 ~ 0.80 | 40.99 ~ 41.00 | 0 % | 3.54 ~ 3.62 | 30.50 ~ 30.52 | 0 % |
  | 2초 | 0.79 ~ 0.80 | 40.98 ~ 41.00 | 0 % | 3.55 ~ 3.62 | 30.51 ~ 30.52 | 0 % |
  | 2.5초 | 0.79 ~ 0.80 | 40.98 ~ 41.00 | 0 % | 3.55 ~ 3.64 | 30.50 ~ 30.51 | 0 % |
  | **3초** | **0.41 ~ 0.46** | **41.49 ~ 41.55** | 약 40 % | **2.05 ~ 2.25** | **32.37 ~ 32.43** | 약 40 % |
  | **4초** | **−0.20 ~ 0.00** | **42.23 ~ 42.32** | 약 77 % | **−0.01 ~ 2.21** | **32.51 ~ 35.03** | 약 48 ~ 76 % |

  | 끝난 지도의 칸별 차이 (cm) | 단단한 흙: \|평균\| | 평균 | 무른 흙: \|평균\| | 평균 |
  |---|---|---|---|---|
  | **정답끼리** | 0.17 ~ 0.70 | −0.15 ~ +0.04 | 0.27 ~ 1.09 | −0.02 ~ +0.03 |
  | 2.5초까지 | 0.35 ~ 1.02 | −0.14 ~ +0.04 | 0.16 ~ 0.94 | −0.04 ~ −0.01 |
  | 3초 | 0.62 ~ 1.22 | **+0.22 ~ +0.58** | **4.49 ~ 4.89** | **+0.70 ~ +1.27** |
  | 4초 | 1.12 ~ 1.30 | **+1.10 ~ +1.24** | **4.49 ~ 6.17** | **−1.15 ~ +5.20** |

  - **한계는 고스트 뒷바퀴가 뒤 차에 닿기 전까지다.** `허용 지연 ≈ (간격 − 축간거리 3.3 m − 여유 1 m) ÷ 속도`로 추정할 수 있다. 2.5초와 3초 사이라는 결과와 맞지만, 간격과 속도를 하나씩만 재서 식 자체는 검증되지 않았다. 이 식대로면 간격 6 m에서 약 0.6초, 12 m를 10 m/s로 달리면 약 0.8초다.
  - **늦으면 덜 빠지는 쪽으로 틀린다.** 지연 4초의 단단한 흙에서 뒤 차는 자국이 없는 땅처럼 달린다 (추가 침하 약 0). 높이만 넣을 때는 반대로 너무 깊이 빠지니, 궤적이 너무 늦을 때 쓸 간단한 대체 방법은 아직 없다.
  - **통신 지연은 여유가 크다.** 로봇 시험에서 잰 지도 반영 지연은 p95 약 274 ms다 (폴링 주기 포함). 이 조건의 한계보다 훨씬 짧다.
  - **고스트 충돌**: 고스트는 SCM을 누르려고 충돌 몸체로 만든다. 처음 재 보니 지연 4 ~ 5초에서 차가 2 ~ 3 m 벗어났는데, 흙 문제가 아니라 뒤 차가 겹친 고스트에 부딪힌 것이었다. 이제 자기 차 앞바퀴 앞 1 m 안에 들어오거나 지나간 고스트 바퀴는 숨긴다 (`GUARD`, 그 궤적은 이미 늦었다). 큰 벗어남은 사라졌다. 이 규칙은 차 진행 방향 기준이라 직선 따라가기에서만 시험했고, `conformance/probe_cross.py`에는 넣지 않았다.
  - **`2.4e-15 m` 민감도**: 교차 시험 때 `Car`를 고치면서 기본 길의 끝점 x가 그만큼 어긋났고, 그것만으로 단단한 흙의 정답 범위가 달라졌다 (추가 침하 0.75 ~ 0.82 -> 0.71 ~ 0.82). 기본 길을 예전 계산으로 되돌리니 예전 값이 표시 자리까지 재현된다. **그래서 위의 교차 시험(90°, 45°, 20°) 값은 앞 차 길이 어긋난 코드로 잰 것이라, 지금 코드로 돌리면 조금 다를 수 있다** (다시 돌리지 않았다). 출발 위치 5가지의 범위도 실제 흔들림을 다 담지 못한다는 뜻이다.
  - **남은 차이**: 단단한 흙에서 뒤 차의 구간 끝 옆 위치가 지연 1, 2초에서 정답과 겹치지 않는다 (정답 1.6 ~ 7.0 cm, 두 프로세스 −6.2 ~ −3.7 cm). 2.5초는 −6.1 ~ −0.7 cm다. 무른 흙에서는 겹친다. 뒤에 정답 범위가 좁게 잡힌 탓으로 보이게 됐다 (아래 "실시간: 활성 영역 줄이기").
  - **다음**: 뒤 차가 실제로 기다리지 않게 바꾼다 (궤적이 없으면 고스트를 쉬게 하고 물리를 계속 돌린다). 이 PC는 뒤 차가 약 0.5배이므로 두 프로세스를 같은 배속으로 맞춰 돌리고, 궤적을 일부러 늦추거나 빠뜨려 이 결과와 맞는지 본다. 아래 "뒤 차가 기다리지 않으면"에서 했다.
- **뒤 차가 기다리지 않으면** (2026-11-01, `python conformance/probe_two_chrono.py --spread 11.8 11.9 12.0 12.1 12.2 --delay 1 --cases base drop0.5 out0.5 out2 late4`, 약 40분):
  지금까지는 궤적이 안 왔으면 뒤 차가 물리를 멈추고 기다렸다. 실제 운용에서는 그럴 수 없으니 뒤 차가 멈추지 않게 바꿨다. 궤적을 1초 늦게 재생하는 버퍼를 두고, 프레임이 비면 사이를 메우고 (간격 1초까지), 그보다 길면 고스트를 쉬게 한 채 달린다. 이 PC에서 뒤 차가 약 0.5배라 두 프로세스를 0.4배속으로 맞췄다.
  **정상 조건에서는 결과가 그대로이고, 궤적이 일부 빠져도 잘 버틴다. 약점은 고정 버퍼다.** 시뮬레이션 시간으로 1.6초만 늦어도 궤적을 거의 다 버린다.

  | 뒤 차 값 | 단단한 흙: 추가 침하 (cm) | 바퀴 높이 (cm) | 고스트 쉼 | 무른 흙: 추가 침하 (cm) | 바퀴 높이 (cm) | 고스트 쉼 |
  |---|---|---|---|---|---|---|
  | **정답** | 0.75 ~ 0.82 | 40.98 ~ 41.02 | | 3.55 ~ 3.64 | 30.50 ~ 30.52 | |
  | 정상 (`base`) | 0.79 ~ 0.80 | 40.99 ~ 41.00 | 0 % | 3.54 ~ 3.62 | 30.50 ~ 30.52 | 0 % |
  | 프레임 50 % 빠짐 (`drop0.5`) | 0.72 ~ 0.81 | 41.01 ~ 41.08 | 0 % | 3.55 ~ 3.61 | 30.51 ~ 30.53 | 0 % |
  | 0.5초 끊김 (`out0.5`) | 0.76 ~ 0.80 | 40.98 ~ 41.01 | 0 % | 3.54 ~ 3.62 | 30.50 ~ 30.52 | 0 % |
  | **2초 끊김** (`out2`) | **0.59 ~ 0.61** | **41.27** | 약 14 % | **3.12 ~ 3.23** | **31.11 ~ 31.17** | 약 13 % |
  | **실제 시간 4초 늦음** (`late4`) | **0.01** | **42.25** | 약 93 % | **−0.05 ~ 0.02** | **35.01 ~ 35.05** | 약 93 % |

  | 끝난 지도의 칸별 차이 (cm) | 단단한 흙: \|평균\| | 평균 | 무른 흙: \|평균\| | 평균 |
  |---|---|---|---|---|
  | **정답끼리** | 0.17 ~ 0.70 | −0.15 ~ +0.04 | 0.27 ~ 1.09 | −0.02 ~ +0.03 |
  | 정상 | 0.47 ~ 1.02 | −0.09 ~ +0.04 | 0.28 ~ 0.94 | −0.04 ~ −0.01 |
  | 프레임 50 % 빠짐 | **0.55 ~ 1.88** | **−0.28 ~ −0.14** | 0.19 ~ 0.90 | −0.04 ~ −0.02 |
  | 0.5초 끊김 | 0.34 ~ 0.79 | −0.19 ~ +0.09 | 0.32 ~ 0.81 | −0.03 ~ −0.01 |
  | 2초 끊김 | 0.35 ~ 0.73 | −0.06 ~ +0.09 | **2.22 ~ 2.50** | **+0.98 ~ +1.14** |
  | 4초 늦음 | **1.27 ~ 1.40** | **+1.23 ~ +1.34** | **5.14 ~ 5.25** | **+5.04 ~ +5.14** |

  - **정상**: 기록을 해시로 비교한 간격 12.0, 12.1 m에서 기다리는 방식과 비트 단위로 같다. 나머지 세 출발 위치는 표시 자리까지만 같고 해시는 비교하지 않았다. 앞 절의 "남은 차이"(단단한 흙의 구간 끝 옆 위치)도 그대로 남는다 (−5.9 ~ −4.1 cm, 정답 1.6 ~ 7.0 cm).
  - **프레임 50 % 빠짐**: 사이를 메워 고스트가 쉬지 않는다. 다만 단단한 흙에서는 궤적이 더 흔들려 지도 차이가 커지고, 옆 벗어남 (최대 6.5 cm, 정답 최대 5.2 cm)과 바퀴 높이 상한이 정답 범위를 조금 넘는다. 빠지는 프레임은 난수 시드 하나로만 정했다.
  - **0.5초 끊김**: 사이를 메워 문제가 없다. 끊긴 구간의 바퀴 높이도 정답과 겹친다. 직선이라 메우기가 쉬운 조건이다.
  - **2초 끊김**: 메우는 한계 1초를 넘어 그 구간을 고스트가 누르지 못한다. 뒤 차가 멈추거나 느려지지는 않지만 흙 결과는 틀어진다 (아래).
  - **실제 시간 4초 늦음**: 0.4배속이라 시뮬레이션 시간으로 1.6초다. 앞 절의 한계 2.5초 안인데도 버퍼 1초를 넘어 프레임이 재생 뒤에 도착하고, 뒤 차가 자국 없는 땅처럼 달린다. **쓸 수 있는 궤적을 버리는 것이므로 고쳐야 한다.** 표의 값은 따라잡기를 넣기 전이다. 아래 "늦은 궤적 따라잡기"에서 고쳤다.
  - **2초 끊김의 영향이 어디까지 가나** (`--spread 11.8 11.9 12.0 12.1 12.2 --delay 1 --cases out2 --outage-at 4`, 약 15분. 짧게는 `--spread 12.0 12.1 --delay 1 --kphi 1e6 --cases out2 --outage-at 4`로 약 4분): 끊김 시작을 4초로 당겨 구멍 뒤 구간을 8.6 m로 늘리고, 차이를 y별로 나눠 봤다. 출력의 "구멍"은 앞 차 중심이 끊긴 동안 지나간 구간 (y −4.1 ~ 1.4 m, 약 5.5 m), "영향권"은 그 양쪽 2 m다. 몫은 그 구역이 전체 지도 평균에 보탠 값이다.

    | 흙 | 구역 | 지도 − 정답 평균 (cm) | 몫 (cm) | 정답끼리 평균 (cm) | 바퀴 높이 차 (cm) |
    |---|---|---|---|---|---|
    | 무른 흙 | 구멍 앞 | −0.02 ~ +0.05 | 약 0 | −0.01 ~ +0.06 | +0.77 ~ +0.85 |
    | | **구멍과 영향권** | **+2.05 ~ +2.34** | **+0.97 ~ +1.12** | −0.02 ~ +0.04 | +1.04 ~ +1.21 |
    | | 구멍 뒤 | −0.05 ~ +0.12 | −0.02 ~ +0.05 | −0.08 ~ +0.07 | −0.09 ~ +0.01 |
    | 단단한 흙 | 구멍 앞 | −0.30 ~ 0.00 | −0.03 ~ 0.00 | −0.29 ~ −0.01 | +0.17 ~ +0.28 |
    | | **구멍과 영향권** | **+0.27 ~ +0.39** | **+0.13 ~ +0.19** | −0.08 ~ +0.01 | +0.42 ~ +0.48 |
    | | 구멍 뒤 | −0.58 ~ −0.15 | −0.24 ~ −0.06 | −0.36 ~ +0.26 | 0.00 ~ +0.20 |

    - **지도 평균 +1 cm는 거의 다 구멍과 그 주변 약 9.5 m에서 나온다.** 6초 시작도 같다 (몫 +1.00 ~ +1.05).
    - **구멍 가운데에서는 뒤 차가 더 판 깊이가 거의 없다.** y −2 m에서 무른 흙은 앞 차 혼자 14.0, 지도 14.2, 정답 17.2 cm이고, 단단한 흙은 5.3, 5.4, 5.9 cm다. 지도 − 정답의 평균은 이 부근에서 무른 흙 약 +4.5 ~ +5 cm로 가장 크다.
    - **영향 범위는 바퀴 위치로 설명된다** (값에 맞춘 해석이고 따로 검증하지 않았다). 앞 차 앞뒤 바퀴가 약 3.3 m 떨어져 있어, 구멍 양쪽 약 1.65 m는 한 축만 지나가고, 두 축 모두 지나가지 않은 곳은 약 2.2 m다. 뒤 차 앞바퀴는 구멍에 3.3 m 먼저 닿아, 바퀴 높이는 구멍 앞에서부터 오른다. 그래서 영향권 2 m는 지도에는 맞지만 바퀴 높이에는 좁고, 표의 "구멍 앞" 바퀴 높이 차도 이 때문으로 보인다.
    - **차는 안정적으로 달린다.** 무른 흙에서 1 m 단위 바퀴 높이 차가 최대 약 4.1 cm까지 커져도 속도는 2.78 m/s를 유지한다 (정답 2.78 ~ 2.79 m/s).
    - **구멍 뒤의 옆 위치 영향은 확정되지 않았다.** 무른 흙의 구간 끝 옆 위치 범위는 넓어졌지만 (4초 시작 −6.7 ~ 5.3 cm, 6초 시작 −4.6 ~ 4.1 cm, 정답 −1.9 ~ 2.8 cm), 간격 12.0, 12.1 m만 보면 옆 위치 차이가 y 7 ~ 8 m에서 거의 0으로 돌아왔다가 끝에서 두 출발 위치가 서로 반대로 벌어진다. 구멍 뒤의 옆 궤적 차이 RMS (5개 출발 위치 1.9 ~ 4.7 cm)를 구멍 뒤만의 정답끼리 값과 비교하지는 않았다. 단단한 흙은 범위가 거의 겹친다 (4초 시작 2.7 ~ 7.6 cm, 6초 시작 6.3 ~ 6.5 cm, 정답 1.6 ~ 7.0 cm).
    - **설명하지 못한 것**: 단단한 흙의 구멍 뒤 −0.58 ~ −0.15 cm는 끊김 때문인지 알 수 없다 (6초 시작에서 끊김이 닿기 전 구간도 −0.32 ~ −0.02 cm이고 정답끼리 범위와 겹친다). 무른 흙의 6초 시작 y 5 ~ 8 m는 가장 깊은 곳이 정답보다 깊은데 칸 평균은 +2 cm다. 옆으로 8 ~ 9 cm 밀린 영향으로 짐작하지만 재지 않았다. 바퀴 높이 차가 y −2 m에서 잠깐 작아지는 것도 설명하지 못했다 (앞뒤로 출렁이는 것으로 짐작).
    - **재현**: 같은 명령을 다른 때 돌려도 기록 해시가 같다 (간격 12.0, 12.1 m). 배속 늦음이 최대 18 ms와 621 ms로 달라도 같았으니, 버퍼 1초 안의 늦음은 결과를 바꾸지 않는다.
  - **조건과 한계**: 0.4배속으로 맞춘 것이지 실시간이 아니다 (뒤 차는 여전히 약 0.5배). 직선, 간격 12 m, 3 m/s 조건뿐이다. 프레임 빠짐과 끊김은 곡선에서 더 나쁠 수 있다. 이 시험의 끊김은 프레임이 영영 사라지는 경우인데, 실제 TCP 끊김은 사라지기보다 늦게 도착할 가능성이 크다 (아래 `stallD`로 쟀다). 고스트 쉼의 %는 전체 스텝 수를 대략 나눈 값이다. 해시 불일치 검사는 뒤 차만 했고 경고는 없었다.
- **늦은 궤적 따라잡기** (2026-11-02, `python conformance/probe_two_chrono.py --spread 11.8 11.9 12.0 12.1 12.2 --delay 1 --cases late4 late8 stall2 stall4 --outage-at 4 --catchup 2`, 약 35분. 짧게는 `--spread 12.0 12.1 --delay 1 --kphi 1e6 --cases stall2 late4 --outage-at 4`로 약 7분):
  고정 버퍼는 늦게 온 궤적을 버렸다. 이제 재생 위치를 목표 (`k - delay`)와 따로 둔다. 밀렸고 받은 궤적이 2프레임 이상 앞에 있으면 R배로 따라가고 (`--catchup`, 기본 4), 받은 궤적 끝에 가까우면 1배로 간다. 뒤 프레임이 이미 온 구멍은 안 온다고 보고 건너뛴다. 궤적이 사라지지 않고 몰려서 오는 경우 `stallD`도 추가했다 (앞 차가 D초 동안 모았다가 한꺼번에 보낸다. 실제 TCP 끊김에 가깝다고 본다).
  **늦게 와도 뒤 차에 닿기 전이면 결과가 정답과 맞는다. 뒤 차에 닿은 뒤 온 궤적은 살리지 못한다.**

  | 뒤 차 값 (출발 위치 5가지) | 단단한 흙: 추가 침하 (cm) | 바퀴 높이 (cm) | 무른 흙: 추가 침하 (cm) | 바퀴 높이 (cm) |
  |---|---|---|---|---|
  | **정답** | 0.75 ~ 0.82 | 40.98 ~ 41.02 | 3.55 ~ 3.64 | 30.50 ~ 30.52 |
  | `late4` 이전 (1.6초 늦음) | 0.01 | 42.25 | −0.05 ~ 0.02 | 35.01 ~ 35.05 |
  | **`late4` 따라잡기 (2배)** | **0.78 ~ 0.80** | **40.98 ~ 41.01** | **3.55 ~ 3.60** | **30.50 ~ 30.52** |
  | `late8` (3.2초 늦음, 2배) | 0.38 ~ 0.47 | 41.50 ~ 41.55 | 2.25 ~ 2.32 | 32.34 ~ 32.36 |

  | 끊긴 구간의 바퀴 높이 (`--outage-at 4`) | 단단한 흙 (cm) | 지도 \|평균\| (cm) | 무른 흙 (cm) | 지도 \|평균\| (cm) |
  |---|---|---|---|---|
  | **정답** | 41.03 ~ 41.05 | 0.17 ~ 0.70 | 30.68 ~ 30.74 | 0.27 ~ 1.09 |
  | `out2` (사라짐) | 41.62 ~ 41.69 | 0.58 ~ 0.74 | 32.33 ~ 32.43 | 1.96 ~ 3.31 |
  | `stall2` 1배 | 41.03 ~ 41.05 | 0.47 ~ 0.93 | 30.66 ~ 30.74 | 0.17 ~ 0.89 |
  | `stall2` 2배 | 41.03 ~ 41.04 | 0.16 ~ 0.54 | 30.70 ~ 30.74 | 0.40 ~ 1.51 |
  | `stall2` 4배 | 41.02 ~ 41.03 | 0.19 ~ 0.51 | 30.71 ~ 30.75 | 0.25 ~ 1.61 |

  | `stall4` (4초 끊김) | 단단한 흙: 끊긴 구간 바퀴 높이 (cm) | 무른 흙: 끊긴 구간 바퀴 높이 (cm) | 무른 흙: 지도 평균 (cm) |
  |---|---|---|---|
  | **정답** | 40.99 ~ 41.01 | 30.56 ~ 30.59 | −0.02 ~ +0.03 |
  | 2배 | 41.22 ~ 41.35 | 31.19 ~ 31.38 | +0.48 ~ +0.92 |
  | 4배 | 41.11 ~ 41.19 | 30.82 ~ 30.91 | +0.48 ~ +0.69 |

  - **한계는 늘지 않는다.** `late8`은 앞서 잰 한계 2.5초를 넘어 지연 3초 측정과 비슷하게 깨진다. `stall4`도 궤적이 올 때쯤 뒤 차가 이미 구멍에 들어가 있어 앞부분을 누르지 못한다 (고스트 바퀴 일부를 숨긴 기록 1 ~ 6 %와 맞다).
  - **빠른 재생은 흙 결과를 크게 틀지 않았다.** 위치만 빨리 움직이고 속도는 기록값을 쓰는데, 끊긴 구간의 바퀴 높이가 4배까지 정답과 0.02 cm 안팎으로 맞는다.
  - **기본은 4배로 정했다.** `stall4`에서 복구가 더 많고 밀림도 빨리 풀린다. 1배는 `stall2` 결과가 가장 깔끔하지만, 끊긴 뒤 지연이 2초로 남아 한계 2.5초까지 여유가 줄어든다.
  - **`late4`의 쉼**: 고스트가 307 ~ 446 스텝 (약 4 ~ 6 %) 쉬는데 빨리 재생은 사실상 없다. 첫 궤적을 기다린 출발 직후로 보이지만 쉰 시점을 따로 확인하지는 않았다. 재생은 받은 궤적 끝을 따라가므로 지연이 1.6초로 유지된다.
  - **조금 넘치는 값**: 무른 흙 `stall2`의 2배, 4배에서 구간 끝 옆 위치 (−1.2 ~ 4.2, 2.0 ~ 3.9 cm)가 정답 (−1.9 ~ 2.8 cm)을 조금 넘고 지도 \|평균\| 상한도 1.09 cm를 넘는다. 1배는 정답 범위와 거의 같다. 빠른 재생의 영향인지 우연한 흔들림인지 구분하지 못했다.
  - **단단한 흙의 옆 위치**: 그동안 정답과 겹치지 않던 구간 끝 옆 위치 (−6 ~ −4 cm)가 `stall2` 2배 (5.6 ~ 7.0 cm)와 4배 (2.3 ~ 7.1 cm)에서는 정답 (1.6 ~ 7.0 cm) 안에 거의 들어온다. 1배는 그대로다 (−6.0 ~ −4.1 cm). 작은 교란으로 길이 갈리는 것으로 보이고, 고정된 치우침은 아닐 가능성이 커졌다. 추정이다.
  - **회귀**: 궤적이 늦지 않은 `base`와 프레임이 사라진 `out2`는 출발 위치 2가지에서 기록 해시가 예전과 같다. `base`는 2배와 4배로, `out2`는 2배로 확인했다. 기본 4배로는 `base`와 `late4`를 출발 위치 2가지로 돌렸고, 5가지 전체 측정은 표에 적은 배수로 했다.
  - **조건과 한계**: 여전히 직선, 간격 12 m, 3 m/s, 0.4배속이다. `late4`는 벽시계 시간으로 늦추는 경우라 같은 조건에서도 기록 해시가 실행마다 달라진다. 4배는 3 m/s에서 스텝당 2.4 cm를 움직이는데, 10 m/s라면 스텝당 8 cm로 칸 크기 5 cm를 넘어 칸을 건너뛸 수 있다 (계산이고 재지 않았다). 속도가 높으면 배수를 제한해야 한다.
- **서로 궤적 받기** (2026-11-11, `python conformance/probe_peer.py --starts -4.1 -4 -3.9` (B 먼저)와 `--starts -24.1 -24 -23.9` (A 먼저), mj_ros, 각각 약 8분. 짧게는 `--kphi 1e6`으로 약 4분):
  지금까지는 앞 차가 보내고 뒤 차가 받는 한 방향이었다. 이제 **두 차가 같은 코드 (peer)로 서로 궤적을 주고받고, 어느 차가 먼저 지나가든 결과가 정답과 맞는다.** 다만 먼저 지나간 차의 자국을 나중 차가 밟기까지 시간 여유가 있어야 한다.
  - **peer**: 자기 궤적을 100 Hz로 보내고, 지도보다 1 mm 넘게 낮아진 칸만 쓴다 (앞 차와 뒤 차를 나누지 않는다). 받은 상대 궤적은 뒤 차와 같은 규칙 (지연 버퍼, 따라잡기, 구멍 건너뛰기, 고스트 숨기기)으로 재생하고, 자기 차에서 15 m보다 먼 고스트는 쉬게 한다. 시작은 서로 준비 알림을 받을 때까지 알림을 되풀이해 맞춘다.
  - **길**: 교차 시험의 직각 교차. A는 x = 0을 +y로, B는 (0, 0)을 +x로 지난다. B의 출발 위치만 바꿔 순서를 바꾼다. 정답은 한 SCM에서 두 대를 달리고 두 차의 기록을 모두 남긴다.
  - **명령의 인자** (예: `python conformance/probe_peer.py --starts -4.1 -4 -3.9 --kphi 1e6` = B가 먼저 지나가는 조건을 무른 흙에서 B 출발 위치 3가지로):

    | 인자 | 뜻 |
    |---|---|
    | `--starts` | B의 출발 위치들. B 길을 따라 교차점 (0, 0)까지의 거리 (m, 음수 = 교차점 앞). 위치마다 한 번씩 돌린다. 0.1 m씩 바꾸는 것은 우연한 흔들림을 보려는 것이다 (정답끼리의 차이가 기준) |
    | `--kphi` | 흙의 단단함. `1e6` 무른 흙, `5e6` 단단한 흙. 빼면 둘 다 |
    | `--hz` (기본 100) | 궤적을 보내는 빈도 |
    | `--delay` (기본 0.2초) | 받은 궤적을 늦춰 재생하는 지연 버퍼 |
    | `--pace` (기본 1) | 실제 시간과 같은 속도로 실행 |
    | `--catchup` (기본 4) | 밀린 궤적을 따라잡을 때의 재생 배속 |
    | `--threads` (기본 2) | 차마다 쓰는 Chrono 스레드 수 |
    | `--angle` (기본 90) | 두 길이 만나는 각도 (도) |
    | `--fast` (기본 켜짐) | 바퀴 주변만 흙을 검사해 계산을 줄인다 |
    | `--keep 폴더` | 결과 파일을 남긴다 |

    A는 늘 y = −14 m에서 출발해 약 5.5초에 교차점을 지나므로, `--starts`가 순서를 정한다:

    | `--starts` | B가 교차점 지나는 시각 | 순서 | 여유 |
    |---|---|---|---|
    | `-4.1 -4 -3.9` | 약 1.8초 | B 먼저 | 약 1.6초 |
    | `-8.1 -8 -7.9` | 약 3.3초 | B 먼저 | 약 0.2초 (부족해서 깨진다) |
    | `-24.1 -24 -23.9` | 약 9.1초 | A 먼저 | 약 3초 |

  | 1배속, 지연 0.2초, 출발 위치 3가지 | 여유 | 나중 차 교차 구간 바퀴 높이: 정답 / 두 프로세스 (cm) | 나중 차 옆 궤적 차이 (같은 출발 정답과) | 결과 |
  |---|---|---|---|---|
  | A 먼저, 단단한 흙 | 약 3초 | 42.18 / 42.18 | 0.0 cm | 맞음 |
  | A 먼저, 무른 흙 | 약 3초 | 34.68 ~ 34.69 / 34.68 ~ 34.69 | 0.0 ~ 0.1 cm | 맞음 |
  | **B 먼저**, 단단한 흙 | 1.55 ~ 1.62초 | 42.18 / 42.18 | 0.0 cm | 맞음 |
  | **B 먼저**, 무른 흙 | 1.61 ~ 1.68초 | 34.73 ~ 34.74 / 34.73 ~ 34.74 | 0.0 cm | 맞음 |
  | B 먼저 (출발 −8 m), 단단한 흙 | **0.16 ~ 0.23초** | 42.42 ~ 42.45 / 42.19 | **23.5 ~ 29.2 cm** | 깨짐 |
  | B 먼저 (출발 −8 m), 무른 흙 | **0.16 ~ 0.23초** | 35.34 ~ 35.50 / 34.67 ~ 34.71 | **39.3 ~ 47.5 cm** | 깨짐 |

  여유 = 나중 차 앞바퀴가 교차 칸에 닿은 시각 − 먼저 차 뒷바퀴가 그 칸을 떠난 시각 (정답 기록). 먼저 지나간 차도 모두 정답과 맞는다. 지도와 정답의 차이는 맞는 경우 모두 −0.01 ~ −0.05 cm로, 단단한 흙 치우침 수준이다. 실시간은 모두 1배속을 지켰고 늦음은 최대 79 ms다.
  - **깨진 경우의 원인**: 정답에서도 B 뒷바퀴가 떠나고 0.16 ~ 0.23초 만에 A 앞바퀴가 도착한다. 두 프로세스는 B 궤적을 0.2초 늦게 재생하므로, 그 장면을 재생할 때 A 앞바퀴가 이미 1 m 안에 와 있다. 충돌을 막는 규칙 (GUARD)이 B 뒷바퀴 고스트를 숨겨 A가 밟을 자리에서 그 한 번의 누름이 빠진다. 고스트 상태를 스텝마다 기록해 확인했다 (재생은 제때였고 빠진 프레임은 없다). A의 흙에서 A 길에서 먼 곳의 B 자국 깊이는 정답과 같다 (13.7 cm).
  - **지연 한계**: 나중 차가 상대 자국을 제대로 밟으려면 여유가 대략 지연 + GUARD 1 m를 지나는 시간 (약 0.35초), 이 조건에서 약 0.55초보다 커야 할 것으로 본다. 0.16 ~ 0.23초는 깨졌고 1.55초 이상은 맞았다. 그 사이는 재지 않았다. 따라가기에서 잰 "허용 지연"과 같은 종류의 한계다.
  - **조건과 한계**: 직각 교차, 두 대, 3 m/s, 출발 위치 3가지. 먼 고스트 쉬기는 A가 먼저인 경우 A 프로세스 스텝의 약 40 %에서 일어났지만 계산이 얼마나 줄었는지는 재지 않았다. 결과 파일을 남기려면 `--keep 폴더`. peer 결과 파일에는 고스트 상태 기록 (`trace`)과 받은 궤적이 들어 있다.
- **시나리오에서 차 여러 대 돌리기** (2026-11-15, `vehicles`, `cosim/vehicle_peer.py`, `sim/vehicle_fleet.py`, 예: `scenarios/two_cars_map.yaml`):
  로봇 시나리오에 `vehicles` 목록을 적으면 차마다 별도 Chrono 프로세스가 뜬다. 차들은 맵 서버로 자국 (`dig`)과 바퀴 궤적 (100 Hz)을 주고받고, 받은 궤적을 고스트 바퀴로 재생해 자기 SCM에 다짐까지 만든다. 위 시험 ("서로 궤적 받기", "늦게 붙기")에서 검증한 규칙을 그대로 옮겼다. 로봇 시뮬레이터는 지도 높이만 받는다 (차와 물리 작용 없음).
  ```
  vehicles:
    soil: {bekker_kphi: 5.0e6}     # SCM 흙 (모든 차 같음. 빼면 단단한 흙 기본값)
    hz: 100                         # 바퀴 궤적 빈도
    delay: 0.2                      # 받은 궤적을 늦춰 재생하는 시간 (s)
    catchup: 4                      # 밀린 궤적 재생 배속
    threads: 2                      # 차마다 Chrono 스레드
    margin: 6.0                     # 차 SCM이 길 양옆, 앞뒤로 덮는 거리 (m)
    cars:
      - {name: car_a, start: [3.0, -14.0], end: [3.0, 26.0], speed: 3.0, t_start: 0.0}
      - {name: car_b, start: [-0.174, -26.0], end: [6.879, 14.0], speed: 3.0, t_start: 0.0, margin: 3.5}   # 10° 기울어져 (3, -8)에서 교차
  ```
  - **차 한 대 = 프로세스 하나** (`cosim/vehicle_peer.py`, chrono 환경): 길 둘레 (+ margin)만 덮는 자기 SCM에 HMMWV 한 대, 다른 차마다 고스트 바퀴 4개. start에서 end까지 직선으로 가고, t_start 전과 end를 지난 뒤에는 제동하고 선다. **선 뒤에도 궤적을 계속 보낸다** (서 있는 차도 흙을 누른다. 시험의 앞 차는 끝에 닿으면 프로세스가 끝났다). 차가 지나는 곳은 지도 높이가 0이어야 한다 (요철을 넣지 않는다. 아니면 시작하지 않고 이유를 알린다).
  - **차 프로세스의 통로** (2026-11-28 정리): 러너와는 ROS 토픽이 아니라 운영체제 파이프 (표준 입출력)로, 맵 서버와는 TCP로 주고받는다.

    | 통로 | 방향 | 오가는 것 |
    |---|---|---|
    | 표준 입력 (파이프) | 러너 → 차 | `GO <시각>` (공용 시각 0), `ROBOT x y` (20 Hz, 양보용 로봇 위치 참값), 입력이 닫히면 끝 |
    | 표준 출력 (파이프) | 차 → 러너 | `READY <바디 목록>`, `POSE <위치들>` (50 Hz, 렌더러와 LiDAR용) |
    | 표준 오류 | 차 → 파일 | 진행 기록 (`vehicles/<차>.log`) |
    | TCP (127.0.0.1) | 차 ↔ 맵 서버 | 지도 쓰기 (자국), 바퀴 궤적, 지도 스냅샷 (맵 서버의 TCP 입구, ROS 없이) |

    ROS를 쓰지 않은 이유: 지금 쓰는 PyChrono 10.0.0은 Python 3.12, 3.13용으로만 배포되고, 이 PC의 ROS2 Humble은 Ubuntu 22.04 시스템 Python 3.10에 묶여 있다.
    그래서 한 프로세스에서 `import pychrono`와 `import rclpy`를 함께 할 수 없다. Chrono 자체 (C++)는 Python 버전과 상관없다.
    Chrono 공식 conda 채널 (`projectchrono`)에서 확인한 배포 (2026-11-28):

    | PyChrono | 배포된 Python |
    |---|---|
    | 7.0 | 3.8, 3.9, 3.10 |
    | 8.0 | 3.8, 3.9, 3.10 |
    | 9.0.1 | 3.12, 3.13 |
    | **10.0.0 (사용)** | **3.12, 3.13** |

    그래서 맵 서버에 TCP 입구를 따로 두었고, 러너와는 파이프로 주고받는다. 덕분에 차 프로세스는 ROS 없이 돈다 (엔진과 ROS에 묶이지 않는 원칙).
    한계: 파이프는 러너가 직접 띄운 자식 프로세스와만 된다. 다른 PC의 차나 따로 띄운 차에는 로봇 위치를 줄 수 없다.
    - **Chrono를 ROS2와 직접 잇는 방법** (지금은 필요 없음):

      | 방법 | 내용 | 부담 |
      |---|---|---|
      | PyChrono 8 (Python 3.10) | Humble과 같은 Python | 구버전. 9에서 이름이 많이 바뀌었고 (예: `ChVectorD` → `ChVector3d`) SCM 기능도 달라 코드를 많이 고쳐야 한다 |
      | Chrono 직접 빌드 | Python 3.10용 바인딩을 소스에서 빌드 | 이 PC에서 몇 시간. 버전을 올릴 때마다 다시 빌드 |
      | ROS2 Jazzy (Python 3.12) | Ubuntu 24.04의 ROS2는 PyChrono 10과 같은 Python | OS 업그레이드. conda로 ROS2를 까는 RoboStack은 Python 3.12 배포가 있는지 확인 필요 |
      | **브릿지 (권함)** | Chrono 쪽은 TCP로 말하고, ROS2 환경 (mj_ros)의 중계 프로세스가 TCP와 토픽 사이를 옮긴다 | 수 ms 더 늦다. 이미 맵 서버가 이 구조다 |

    - **브릿지**: 맵 서버 (`sim/map_server_node.py`)가 이미 브릿지다. ROS2 노드이면서 TCP 입구를 열어, Chrono 차가 TCP로 쓴 자국과 궤적이 ROS2 토픽 (`/map/updates` 등)으로 나가고
      ROS2 쪽 참가자 (러너, Godot 중계기)가 받는다. 나머지 메시지도 같은 방식으로 옮길 수 있다.
      ```
      차 프로세스 (chrono, 3.12)  ──TCP──  브릿지 (mj_ros, 3.10, rclpy)  ──ROS2──  러너, 렌더러, 다른 PC
         POSE (차 바디 위치)        →        /tf 로 발행
         ROBOT (로봇 위치)          ←        /tf (base) 또는 로봇 추정 위치 구독
      ```
      지금 러너가 파이프로 하던 일을 브릿지가 TCP로 대신하면, 러너 없이도, 다른 PC에서도 차가 ROS2 세계와 이어진다 (러너 나누기와 맞는다).
      만들 때 볼 것: 한 번 더 거쳐 수 ms 늦다 (위치 50 Hz, 로봇 위치 20 Hz에는 문제없다). 메시지에 시뮬레이션 시각을 실어야 한다 (차는 공용 시각, ROS2는 `/clock`).
      JSON과 ROS2 표준 메시지 (`tf2_msgs/TFMessage` 등) 사이 변환은 브릿지 한 곳에만 둔다.
      이미 만들어진 도구로 **rosbridge** (`rosbridge_suite`)도 있다: ROS2 쪽 웹소켓 서버에 ROS 없는 프로그램이 JSON으로 발행·구독한다 (Chrono 쪽은 `roslibpy` 같은 순수 Python, 3.12에서도 된다).
      설치가 하나 늘고 JSON 웹소켓이라 큰 데이터 (점군, 지도)에는 느리다. 작은 메시지 (위치, 명령)는 rosbridge, 지도처럼 큰 것은 지금처럼 맵 서버 TCP가 낫다.
    - 정리: 러너가 차를 직접 띄우는 지금은 파이프로 충분하다. 러너를 나누거나 (위 "러너가 하는 일") 차를 다른 PC에서 돌릴 때 브릿지를 만든다.
  - **공용 시계**: 러너가 모든 차가 준비 (맵 서버에 붙고 SCM 만들기, 약 10초)되기를 기다렸다가 "1초 뒤 벽시계 시각 = 시뮬레이션 0초"를 알린다. 차는 실시간 1배로 가고, 궤적의 스텝 번호가 공용 시각이다. 그래서 `vehicles`가 있으면 러너가 `--map-server`와 `--realtime`을 자동으로 켠다. 같은 프로세스 Chrono (`chrono`)와 같이 쓸 수 없다.
  - **끝**: 러너가 끝나면 차의 표준 입력을 닫는다. 차는 마지막 자국과 궤적 끝을 보내고 지도 대조 뒤 끝난다 (러너가 늦어도 시나리오 시간 + 5초에 스스로 끝난다).
  - **렌더러**: 차는 준비될 때 HMMWV 바디와 메쉬 목록을, 달리는 동안 바디 위치를 50 Hz로 표준 출력에 보낸다. 러너는 이것을 같은 프로세스 Chrono와 같은 방식으로 장면 매니페스트와 `/tf`에 넣는다 (바디 이름은 `car_a_Chassis_body`처럼 차 이름이 앞에 붙는다). 그래서 Godot, RViz 쪽은 고칠 것이 없었다.
  - **결과** (처음 시나리오: 앞 차와 12 m 뒤의 뒤 차가 같은 줄 x = 3 m를 지나가고 로봇이 25초에 출발해 자국을 넘는다):

    | | 단단한 흙 (5e6) | 무른 흙 (1e6) |
    |---|---|---|
    | 차 실시간 늦음 최대 (car_a / car_b) | 0.10 / 0.15초 | 0.15 / 0.85초 (따라잡기로 회복) |
    | 자국 | x 2.1 ~ 2.3 m, 3.8 ~ 4.0 m에 깊이 약 6 cm (시험의 정답 끝 깊이 약 6.0 cm와 비슷) | |
    | 지도 대조 (해시 불일치) | 0 | 0 |
    | 로봇 | 자국을 넘어 5.9 m 전진 | 첫 자국 (x 2.3 m)에서 멈춤, 넘어지지 않음 |

  - **뒤 차를 10° 엇갈리게** (2026-11-15, 지금 `scenarios/two_cars_map.yaml`): 같은 줄을 따라가면 자국이 두 줄로만 보여, 뒤 차 길을 10° 기울여 앞 차 자국을 X자로 가로지르게 했다.
    - 길: car_b (−0.17, −26) → (6.88, 14), car_a와 (3, −8)에서 교차. 기울어진 길은 축 정렬 SCM을 x로 7 m 넓히므로 car_b만 `margin: 3.5` (차마다 `margin`을 따로 줄 수 있다)로 줄이고, 요철 패치를 x −9.5 ~ −5로 옮겼다 (차 SCM 영역의 지도 높이는 0이어야 한다).
    - 결과 (단단한 흙, 한 번): 차 늦음 최대 0.035 / 0.042초, 지도 대조 0, car_b는 10° 선을 3 cm 안으로 따라갔다. **로봇 5.6 m 전진, 넘어지지 않음** (평행 5.9 m).

      | y (m) | 자국 x (m), 깊이 5 ~ 6.4 cm | 모양 |
      |---|---|---|
      | −9, −8 | 2.0, 3.8 | 교차점. 두 차 자국이 겹쳐 6 ~ 6.4 cm로 조금 더 깊다 |
      | −4 | 2.1, 2.8, 3.9, 4.6 | 갈라지기 시작 |
      | 0 (로봇이 넘는 곳) | 2.1, 3.45 ~ 3.95 (두 자국이 옆으로 붙어 폭 50 cm), 5.3 | 세 줄, 간격 약 1.5 m |
      | 9 | 2.1, 3.8, 5.1, 6.9 | 네 줄 |

    - **교차점을 y = −3에 두었을 때**: y = 0에서 자국 네 줄 (2.1, 2.7, 3.8, 4.4 m)이 약 0.6 m 간격으로 놓여, 로봇이 세 줄을 넘고 몸통 x 4.0 m (앞발이 네 번째 줄)에서 더 가지 못했다 (넘어지지는 않음, 4.0 m). 자국 간격이 보폭과 맞물려 발이 계속 자국에 빠지는 것으로 보인다 (확인하지 않음). 차가 아니라 보행의 한계라, 교차점을 y = −8로 옮겼다.
  - **차가 지나가는 동안 로봇 걷기** (2026-11-18, `scenarios/two_cars_walk.yaml`): 차 두 대는 위와 같고, 로봇만 3초에 출발해 차가 막 낸 자국을 밟는다 (24초).
    0초에 출발하면 9.4초쯤 x 3.3 m에서 car_b 옆을 스치므로 3초로 정했다. 로봇과 차 사이에 물리 작용은 없다 (로봇은 지도 높이만 받는다).
    - 결과 (업데이트 창을 끈 뒤 두 번): 로봇 실시간 1.0배, 늦음 최대 0.04초, 7.14 m 전진, 넘어지지 않음, 0.35 m/s로 고르게 걸었다. 차 늦음 최대 car_a 0.04 / 0.11초,
      car_b 0.15 / 0.17초 (한 순간 튀었다가 곧 0.02초로 돌아온다), 지도 대조 0.
    - 새 자국 밟기: car_a 자국 (x 2.1)은 생긴 지 약 4초 뒤 (8.5초), 두 차가 합쳐진 자국 (x 3.7)은 car_b가 지나간 지 약 3.6초 뒤 (13.2초), car_b 자국 (x 5.3)은 17.9초.
    - 가장 가까웠던 때: car_b가 9.6초에 로봇 앞을 지나가며 차 중심과 로봇 몸통 중심 사이 2.26 m (차 폭을 빼면 약 0.8 m 틈, 겹치지 않음). car_a는 2.34 m.
    - **CPU 여유가 작다**: 이 PC (6코어)에서 차 둘이 각 약 1.9코어 (Chrono 스레드 2개), 로봇이 약 0.5코어, 맵 서버까지 돌리면 여유가 1코어 남짓이다.
      PC를 켠 뒤 자동으로 뜬 우분투 소프트웨어 업데이터 (`update-manager`)가 코어 하나를 계속 쓰자 car_b가 8초부터 실시간의 약 0.9배로만 돌아 늦음이 계속 늘었다
      (첫 실행 2.41초, 둘째 1.42초. 차는 늦으면 최대 속도로 따라잡게 돼 있지만 CPU가 없었다). 업데이터를 끄니 위처럼 돌아왔다.
      차가 늦게 도는지 의심되면 `top`으로 다른 무거운 프로세스를 먼저 본다. 차 위치 기록 (`vehicles/<차>.json`의 `track`)의 마지막 칸 `lag`가 그 순간의 늦음이다.
  - **차가 로봇에게 양보** (2026-11-18, `vehicles.yield_to_robot`, `scenarios/two_cars_yield.yaml`): 같은 프로세스 Chrono의 양보 (위 DIS 콘솔 절 "양보")와 같은 규칙이다.
    차 앞 진로 (차체 중심 기준 앞 0 ~ 9 m, 옆 ±1.8 m, `yield_ahead`, `yield_half_width`)에 로봇이 있으면 제동하고 기다렸다가, 로봇이 벗어나면 다시 출발한다.
    - 로봇 위치: 러너가 로봇 몸통 위치 (시뮬레이터 참값, 운전자가 로봇을 보는 셈)를 차 프로세스 표준 입력으로 20 Hz로 보낸다 (`ROBOT x y` 줄). 차는 50 ms마다 입력을 비우고 판단한다.
      `sys.stdin.readline`은 줄을 미리 버퍼에 읽어 `select`가 남은 줄을 알려 주지 않아, 입력을 직접 읽어 줄로 나눈다 (`StdinLines`). 그 덕에 러너가 끝난 것도 50 ms 안에 안다 (예전 0.2초).
    - 시나리오: `two_cars_walk`에서 car_b만 6초 늦게 출발하고, 로봇은 24초에 선다 (계속 걸으면 32초쯤 지도 끝 x 10 m에서 떨어졌다).
    - **울퉁불퉁한 노면 더하기** (2026-11-22): 넓힌 지도 (x ±16 m)에서 로봇이 자국을 넘은 뒤 서지 않고 x 10.6 ~ 14.5 m의 요철 (±1.5 cm, `rough_rut`과 같은 세기)과
      6 cm 오르막 (x 12.5 ~ 14.5 m)을 지나 43초에 x 약 13.8 m에서 선다 (46초). 요철은 차 SCM 영역 (x −3.7 ~ 10.4 m: 지도 높이가 정확히 0이어야 한다) 밖에 둔다.
      둔덕 (`bump`)은 가우스라 영역 밖에도 아주 작은 값 (약 1e-16 m)이 남아 차가 시작하지 않으므로 쓰지 않는다.

      | 구간 | x (m) | 속도 | 몸 기울기 최대 (좌우 / 앞뒤) |
      |---|---|---|---|
      | 평지 + 차 자국 (3 ~ 30초) | 0 → 9.3 | 0.346 m/s | 3.4° / 5.7° |
      | 요철 (31 ~ 37초) | 9.7 → 11.7 | 0.335 m/s | 4.6° / 3.8° |
      | 요철 + 오르막 (37 ~ 43초) | 11.7 → 13.7 | 0.332 m/s | 6.7° / 4.8° |

      넘어지지 않음, 실시간 1.0배, 양보 9.05초, 차 늦음 0.18 / 0.11초, 지도 대조 0.
    - 결과 (두 번 같음): car_b가 12.4초에 로봇이 앞 8.3 m에 들어오자 멈춰 (x 2.96, y −8.31) **9.1초 기다렸고**, 21.4초에 로봇이 진로를 벗어나자 (x 약 6.2 m) 다시 출발해
      로봇 뒤로 지나갔다 (차 중심과 로봇 사이 최소 약 3.8 m). car_a는 로봇이 진로에 들어오기 전에 지나가 양보하지 않았다. 로봇 7.28 m, 넘어지지 않음, 실시간 1.0배, 차 늦음 0.03초, 지도 대조 0.
      차 결과에 `yields` (양보 횟수), `yield_s` (양보한 시간)가 있고, 위치 기록 `track`의 마지막 칸 `yielding`이 그 순간 양보 중인지다.
    - 남은 것: 차끼리는 서로 보지 않는다 (앞 차가 양보로 서면 뒤 차가 뚫고 지나갈 수 있다. 이 시나리오는 car_a가 먼저 지나가 일어나지 않는다). 양보는 직선 진로만 본다.
      **정함 (2026-11-28)**: 차는 NPC로 둔다 (간단하게). 차끼리 서로 보기는 하지 않고, 시나리오에서 출발 시각과 길로 겹치지 않게 맞춘다. 로봇 쪽에 집중한다.
  - **로봇이 스스로 차를 기다렸다 건너기** (2026-11-22, `scenarios/two_cars_cross.yaml`, 로봇 쪽 `control/vehicle_guard.py`): 로봇이 요철을 걷고,
    차 두 대가 지나가기를 LiDAR로 보고 스스로 서서 기다렸다가, 두 차의 자국을 가로질러 건넌다.
    - **차 감시** (`controller.perception.vehicle_guard`): 로봇이 아는 값만 쓴다 (센서 좌표 LiDAR 점, 장착 위치, 스캔 시각의 추정 자세. 점의 label이나 차 위치는 모른다).
      몸통보다 `min_height` (0.15 m, 땅에서 약 0.4 m) 넘게 높은 점이 로봇 방향 기준 앞 `near` ~ `ahead` (0.3 ~ 8.5 m), 좌우 ±`side` (15 m) 안에 `min_points` (10)개 넘게 있으면
      걸음 시계에 속도 0을 넣어 서고, `clear_s` (2초) 동안 안 보이면 운용자 명령으로 돌아간다. 좌우를 넓게 보는 것은 다가오는 차를 미리 보기 위해서다 (앞쪽 180° LiDAR).
      MOP: `guard_holds` (선 횟수), `guard_hold_s` (기다린 시간), `guard_events` ([시각, hold | go, 본 점 수]). 시험: `test_perception.py`의 `test_vehicle_guard_holds_and_clears`.
    - 한계: 차의 진로를 모르고 높이로만 본다. 감시 범위 안에 서 있는 차가 있으면 그 차가 떠날 때까지 기다린다 (그래서 이 시나리오는 차의 출발점과 끝을 좌우 ±15 m 밖에 둔다).
      로봇은 차 길에서 충분히 떨어져 (약 6 m) 서므로 차의 양보 영역 (±1.8 m) 밖이다. 가까이 서면 차는 로봇을, 로봇은 차를 기다려 둘 다 멈출 수 있다.
    - 결과 (차 16초 출발, 기다리는 동안 0.25 m/s로 바꿈, 흙 5e6일 때 한 번. 지금 시나리오는 흙 1e7: 아래 6): 로봇이 1 ~ 8.2초에 요철 (x 0.4 ~ 2.2 m)을 걷고, 길 가까이 와서 18.0초에 car_a가 보이자
      x 5.7 m (car_a 길에서 3.3 m)에서 섰다. car_a가 23.4초, car_b가 27.8초에 y = 0을 지나고 (로봇과 최소 3.3 m, 6.4 m), 34.6초에 두 차가 다 벗어나 2초 비자
      다시 걸어 (16.6초 기다림) 44.0 ~ 58.5초에 자국 네 줄 (x 8.2, 9.8, 11.4, 13.0 m)을 건넜다. 77초에 x 16.1 m에서 섰다. 실시간 1.0배, 지도 대조 0, 차 늦음 0.18 / 0.28초.
    - 다듬은 과정:
      1. 처음 (교차점 y = −8, 감시 앞 4 m): 로봇이 섰지만 기울어진 길의 car_b가 y가 커질수록 멀어져 감시 범위를 잠깐 벗어나, 0.24초 동안 다시 걸으려 했다.
         비어 있다고 보는 시간을 1.5초에서 2초로 늘렸다.
      2. 그다음 실행에서 로봇이 y = 0의 x 약 10 m, car_a 오른쪽 자국과 car_b 왼쪽 자국이 옆으로 붙은 **폭 50 cm 자국**에서 6초 버티다 넘어졌다 (그 전 실행은 건넜다).
         교차점을 y = −18 m로 옮겨 y = 0에서 두 차가 3.2 m (트랙 폭 1.6 m의 두 배) 어긋나게 했다. 자국 네 줄이 1.6 m 간격으로 고르게 놓인다.
      3. 그러자 car_b 길이 로봇에서 더 멀어져 (y = 0에서 x 12.2 m) 감시 범위를 앞 8.5 m로 넓혔다. 앞을 넓게 보면 출발 전부터 서 있는 차가 보여 로봇이 요철 전에 서므로,
         차 출발점을 감시 범위 밖 (car_a y −20 m, car_b y −32 m)으로 옮기고 지도를 x ±20 m, y ±38 m로 넓혔다.
      4. **너무 멀리서 기다렸다** (8초 출발: x 2.9 m, car_a 길에서 6 m). 로봇은 길을 모르고 차가 처음 보이는 자리에 서므로, 차 출발을 16초로 늦춰
         로봇이 요철을 지나 길 가까이 왔을 때 차가 나타나게 했다 (x 5.7 m, 길에서 3.3 m. 차의 양보 영역 ±1.8 m 밖).
      5. **자국에서 가끔 넘어졌다**: 깊이 5 ~ 6 cm 자국 네 줄을 건너다 넘어지는 실행이 있었다. 기다리는 동안 운용자 명령을 0.25 m/s로 바꾸는 것을 재 봤다
         (측정용 사본, 각 5번).

         | 자국을 건너는 걸음 | 건넘 / 실행 | 넘어진 곳 |
         |---|---|---|
         | 0.35 m/s | 3 / 5 (앞선 2번까지 4 / 7, 57 %) | 마지막 자국 (x 13.0 ~ 13.4 m) 2번 |
         | **0.25 m/s (지금)** | **4 / 5 (80 %)** | 세 번째 자국 (x 11.2 m) 1번 |

         느린 걸음이 조금 낫지만 넘어짐이 없어지지는 않는다 (실행 수가 적어 차이가 확실하지 않다). 다시 걷는 시각 (34.4 ~ 35.4초, 실시간이라 실행마다 다르다)에 따라
         자국에 발이 닿는 순간이 달라진다.
      6. **흙을 2배 단단하게** (`bekker_kphi` 5e6 → 1e7, 느린 걸음은 그대로): 자국이 5 ~ 6 cm에서 **약 3 cm** (2.8 ~ 3.4 cm, 폭 20 ~ 25 cm, 1.6 m 간격)로 얕아지고
         **5번 모두 건넜다** (16.1 m, 한 번은 15.9 m). 침하가 흙 값의 약 −1/n승 (n = 1.1)이라 2배면 약 1.9배 얕아진다는 예상과 맞는다. 이 값을 시나리오에 넣었다.
         남은 것: 깊은 자국 (5 ~ 6 cm) 여러 줄을 넘는 보행기 능력 (따로).
    - `--no-vehicles` (2026-11-28): 시나리오의 차를 빼고 돌린다 (CPU 여유가 없을 때, 드론이나 로봇만 볼 때). 차를 기다리는 시간까지 맞춘 시나리오라
      `two_cars_cross`는 로봇이 기다리지 않고 계속 걸어 77초 전에 지도 끝 (x 20 m)에서 떨어진다.
    - 확인: `python -m sim.runner scenarios/two_cars_cross.yaml` (약 90초, `--godot`로 화면). MOP의 `guard_events`가 `[(18.04, 'hold', 13), (34.6, 'go', 0)]`처럼 한 번 서고 한 번 걸으면 된다.
      흙 1e7 + 느린 걸음으로 5번 모두 건넜다 (위 6).
  - **사람이 로봇을 몰고, 로봇이 닿으면 차가 지나가기** (2026-11-28, `--cmd-vel`, `start_when`, `scenarios/two_cars_teleop.yaml`):
    ```
    # 터미널 1 (mj_ros, ROS_DOMAIN_ID 같게)
    python -m sim.runner scenarios/two_cars_teleop.yaml --cmd-vel --godot
    # 터미널 2: 키보드 원격 조종 (i 앞, , 뒤, j/l 돌기, k 멈춤, q/z 빠르게/느리게). 자국을 건널 때는 0.25 m/s 정도로
    ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.25 -p turn:=0.5
    ```
    - **`--cmd-vel`**: 러너가 ROS2 `/cmd_vel` (`geometry_msgs/Twist`, linear.x, angular.z)을 받아 같은 프로세스 보행 알고리즘에 넣는다 (`--ros2`, `--realtime` 자동).
      제어 주기마다 받은 것 중 마지막을 쓰고, 값이 바뀔 때만 `set_command` 이벤트 (`source: cmd_vel`)로 기록해 실행 폴더의 `scenario_replay.yaml`로 다시 돌릴 수 있다 (차는 실시간이라 같지 않다).
      보행 알고리즘을 별도 노드로 돌리면 (`--controller-node`) 그 노드가 `/cmd_vel`을 직접 받으므로 함께 쓰지 않는다. 보행기 속도 상한은 앞뒤 1.0 m/s, 회전 1.5 rad/s.
      `teleop_twist_keyboard` 기본 속도는 0.5 m/s라 `speed:=0.25`로 시작하길 권한다 (아래 결과).
    - **`/cmd_vel` 처리 구조** (`--cmd-vel`, 같은 프로세스 보행 알고리즘):
      ```
      [터미널 2] teleop_twist_keyboard
         │ 키를 누를 때마다 /cmd_vel (geometry_msgs/Twist) 발행. ROS_DOMAIN_ID 같게, DDS
         ▼
      [러너 sim.runner, 50 Hz 제어 반복 (20 ms)]
       ① ROS2 노드 "mujoco_sim"의 /cmd_vel 구독 (sim/ros2_bridge.py enable_cmd_vel)
            콜백이 받은 메시지를 목록에 쌓는다 (linear.x, angular.z만. linear.y 등은 버림)
       ② 제어 주기마다 take_cmd_vel(): spin_some으로 쌓인 메시지를 처리하고 가져온다
            그중 마지막 것만 쓴다. 이전 명령과 다르면 sim.command = (vx, wz), 보행 알고리즘에 set_command,
            이벤트 기록 {t, set_command, vx, yaw_rate, source: cmd_vel} -> scenario_replay.yaml
       ③ step_control() -> 보행 알고리즘 ControllerNode.step (control/node.py)
            a. 운용자 명령은 op_cmd로 기억
            b. 차 감시 (vehicle_guard): 차가 보이면 걸음 시계에 속도 0, 아니면 op_cmd
            c. 걸음 시계 (control/clock.py): 가속 제한 0.5 /s² -> 명령이 서서히 바뀐다 (cmd_f)
            d. 트롯 보행기 (control/trot.py): cmd_f + 방향 유지 + 속도 되먹임, 상한 1.0 m/s, 1.5 rad/s
               -> 보폭, 디딜 곳 (LiDAR 지형 지도), 다리 궤적 -> 관절 목표
       ④ 연결 지연 (시나리오 설정만큼 주기를 늦춰 실행, ROS 배치와 같게) -> 모터 (PD, 토크 한계)
       ⑤ MuJoCo 물리 (2 ms x 10) -> 같은 주기에 드론 갱신 (참값), 차에 로봇 위치 (20 Hz), 렌더 스트림 /tf
      ```
      - 받기는 별도 스레드 없이 ②에서 노드를 돌릴 때만 처리한다: 명령은 늘 제어 주기 경계에서 들어가고 물리 계산 도중에 끼어들지 않는다.
      - 한 주기에 여럿 오면 마지막 것만 쓴다. 키보드 도구는 키를 누를 때만 보내므로 키를 떼도 마지막 명령이 유지된다 (멈추려면 k로 0을 보낸다).
      - 명령이 바뀔 때만 기록한다 (같은 값이 계속 와도 하나). 차 감시는 운용자 명령보다 먼저다 (차가 보이면 i를 눌러도 선다).
      - 가속 제한 때문에 0에서 0.2 m/s까지 약 0.4초에 걸쳐 오른다. 키를 누른 뒤 움직이기까지 DDS 전달 (수 ms) + 다음 주기까지 최대 20 ms + 연결 지연 + 가속 제한으로,
        체감 약 0.1 ~ 0.5초.
    - **`--cmd-vel`과 `--controller-node`의 차이**: 둘 다 `/cmd_vel`로 몰 수 있다. 차이는 보행 알고리즘이 어디서 도느냐와 그에 따라 명령을 누가 받느냐다.
      ```
      --cmd-vel (같은 프로세스)
        teleop ─/cmd_vel→ [러너: 받기 -> 보행 알고리즘 -> 물리]            한 프로세스

      --controller-node (별도 노드)
        teleop ─/cmd_vel──────────────→ [보행 알고리즘 노드 control/ros_node.py]
                                             ↑ /robot/low_state   │ /robot/low_cmd
        [러너: 물리, 로봇 센서] ──────────────┘                      ↓
                ↑──────────────────────────────────────────────────┘
                (LiDAR 점군은 ROS 토픽으로, 시나리오 명령은 /cmd_vel_stamped로)
      ```

      | | `--cmd-vel` | `--controller-node` |
      |---|---|---|
      | 보행 알고리즘 위치 | 러너 안 (같은 프로세스) | 별도 ROS2 노드 (다른 프로세스, 다른 PC도 가능) |
      | `/cmd_vel`을 받는 쪽 | 러너가 받아 넘김 | 보행 알고리즘 노드가 직접 |
      | 명령이 들어가는 때 | 다음 제어 주기 경계 (최대 20 ms 뒤) | 노드가 받는 즉시 (다음 로봇 상태 처리 때) |
      | 로봇 상태와 관절 명령 | 함수 호출 (메시지 없음) | ROS2 토픽 `/robot/low_state`, `/robot/low_cmd` (실제 로봇과 같은 경계) |
      | 통신 늦음 | 시나리오에 정한 연결 지연을 흉내 | 실제 ROS2 전달 늦음 (실행마다 조금씩 다름) |
      | LiDAR | 같은 프로세스로 점을 건넴 | ROS2 점군 토픽 |
      | 시나리오 명령 이벤트 | 함수 호출로 바로 | 러너가 시각을 붙인 `/cmd_vel_stamped` (그 시각부터 적용) |
      | `/cmd_vel` 기록 (재현) | 됨 (`scenario_replay.yaml`) | 안 됨 (러너는 노드가 받은 `/cmd_vel`을 모른다) |
      | 차 감시 결과 (MOP `guard_*`) | 나옴 | 감시는 노드 안에서 동작하지만 MOP에 안 나옴 |
      | 결정성 | 같은 입력이면 같은 결과 (차가 없을 때) | 메시지 도착 시각에 따라 조금씩 다름 |
      | CPU | 프로세스 하나 | 프로세스 하나 더 + 메시지 변환 |
      | 쓰임 | 시험, 조종, 재현 | 실제 로봇 배치 흉내, 알고리즘을 다른 PC나 다른 구현으로 바꿔 끼우기 |

      로봇을 몰아 보며 시나리오를 시험할 때는 `--cmd-vel` (가볍고 조종 기록이 남는다), 보행 알고리즘을 실제 로봇과 같은 경계로 떼어 시험할 때는 `--controller-node`.
      `--controller-node`도 `two_cars_teleop` (차 두 대, Godot)와 함께 잘 돌았다 (2026-11-28, 사용자 확인). 둘을 함께 켜면 러너가 시작할 때 막는다.
    - **어느 쪽이 범용적인가**: 연결 구조로는 `--controller-node`가 더 범용적이다.
      - 실제 로봇과 같은 경계: 보행 알고리즘이 별도 ROS2 노드로 돌고 로봇 상태 (`/robot/low_state`)와 관절 명령 (`/robot/low_cmd`)을 토픽으로 주고받는다 (Unitree LowState/LowCmd를 본뜸).
      - 바꿔 끼우기: 같은 토픽만 지키면 보행 알고리즘을 다른 언어, 다른 PC, 다른 구현으로 바꿔도 시뮬레이터는 그대로다.
      - 실제 통신을 겪는다 (ROS2 전달 늦음, 순서 뒤바뀜, CPU 부하). `/cmd_vel`을 노드가 직접 받아 Nav2 같은 ROS2 도구도 그대로 붙는다.
      - 그래도 같은 프로세스 (`--cmd-vel` 또는 기본)가 필요하다: 같은 입력이면 같은 결과 (재현, 조종 기록), 실시간에 묶이지 않는 최대 속도 (대량 시험, 학습),
        알고리즘 내부 상태가 MOP에 바로 나온다.
      - 두 모드는 같은 보행 알고리즘 코드 (`ControllerNode`)를 쓴다. `test_ros_equivalence`가 두 모드의 로봇 움직임이 같은지 확인한다. 어디에 두고 어떻게 잇느냐만 다르다.
      - 정리: 시험·재현·학습은 같은 프로세스, 통합·배치 흉내·다른 구현이나 실제 로봇 소프트웨어 붙이기는 `--controller-node`. 더 엄격한 실시간 배치 흉내는 C++ 실시간 코어 (`sim.rt_link`).
      - 남은 것 (`--controller-node` 보완, 약 1시간): (1) 러너가 `/cmd_vel`을 적용하지 않고 듣기만 해서 조종 기록을 재현 시나리오에 남기기.
        (2) 보행 알고리즘 노드의 추정 메시지 (`/control/estimate`)에 차 감시 상태를 실어 MOP에 `guard_*`가 나오게 하기.
    - **넘어짐** (사람이 몬 두 번, 2026-11-28): 둘 다 0.25 m/s였고 car_a 바퀴 자국 (깊이 약 3 cm)에서 뒷다리가 걸려 앞으로 못 가고 버티다 뒤로 넘어졌다
      (x 8.3 m, y +0.5 m / x 9.9 m, y −2.4 m). 자동 시험 (y = 0 직진 0.25 m/s)은 건넜다. 사람이 몰면 자국에 닿는 자리, 각도, 순간이 매번 달라 약점이 드러난다.
      속도를 줄이는 것 (`speed:=0.2 turn:=0.3`)은 조금 나을 수 있지만 보장하지 않는다. 요령: 자국과 직각으로 곧게 들어가고, 자국 위에서 멈췄다 출발하지 않는다.
      남은 것: 보행기가 자국을 넘게 고치기 ("깊은 자국 넘기"와 같은 일), 또는 조종 시나리오의 자국을 더 얕게 / 조종 속도 상한.
    - **조건 출발** (`vehicles.cars[].start_when: {robot_in: [x0, y0, x1, y1], delay: 초}`): 차는 제동하고 기다리다가, 로봇 몸통 (참값)이 사각형 안에 들어오면 delay초 뒤 출발한다.
      러너가 20 Hz로 조건을 보고 차 프로세스 표준 입력에 `START`를 준다 (`t_start`는 쓰지 않는다). 차 결과에 `started_s` (출발 시각, 조건이 안 맞았으면 None).
    - **시나리오** `two_cars_teleop`: `two_cars_cross`와 같은 지형, 차 길, 드론, 차 감시. 로봇 명령 이벤트는 없고 (사람이 몬다), 차 두 대는 로봇이 x 4 ~ 7 m, y −3 ~ 3 m
      (car_a 길에서 2 ~ 5 m 앞)에 들어오면 출발한다. 차 감시는 차가 지나가는 동안 운용자 명령과 상관없이 로봇을 세운다. 사람이 로봇을 차 길 가까이 몰면 차가 양보한다. 20분.
    - **확인** (`ros2 topic pub -r 5 /cmd_vel ...`로 사람 대신 계속 앞으로):

      | 명령 | 차 출발 | 차 감시 | 결과 |
      |---|---|---|---|
      | 0.35 m/s | 12.0초 (로봇 x 4.01 m) | 13.9 ~ 30.1초 섬 | 첫 자국 근처 (x 8.4 m)에서 넘어짐 |
      | **0.25 m/s** | 16.9초 (로봇 x 4.00 m) | 18.9 ~ 34.6초 섬 | 자국 네 줄을 건너 17.0 m, 넘어지지 않음 |

      `/cmd_vel` 명령은 0.02초에 들어가 재현 시나리오에 기록됐다. 차 늦음 0.29 ~ 0.44초, 지도 대조 0. 로봇을 계속 앞으로 몰면 지도 끝 (x 20 m)에서 떨어진다 (사람이 세운다).
  - **넓은 지면과 화면 LOD** (2026-11-22): 처음 지면은 20 m × 20 m (x, y ±10 m)라 차가 지도 밖 (y −26 ~ 26 m)에서 출발하고 끝났고, Godot는 로봇 둘레 12 m × 12 m만 그렸다.
    - `two_cars_*` 세 시나리오의 세계 지도를 x ±16 m, y ±34 m (5 cm 칸 641 × 1361 = 약 87만 칸)로 넓혀 차 길과 차 SCM을 다 덮었다.
      로봇 물리 (MuJoCo)에는 로봇 둘레 창 (`terrain.window: [4, 4]`)만 올린다. 로봇 결과는 그대로다 (`two_cars_map` 5.60 m, `two_cars_walk` 7.14 m, `two_cars_yield` 7.28 m, 양보 9.05초).
    - 차 프로세스는 지도와 비교할 때 지도 전체를 합성하던 것을 쓰는 칸을 감싸는 범위만 합성하게 고쳤다.
    - Godot: 거리별 LOD 두 단계. 가까운 땅 (로봇 둘레 12 m × 12 m, 5 cm 칸, 4 Hz)과 먼 땅 (세계 지도 전체, 25 cm 칸, 1 Hz). 위 Godot 절 "먼 땅".
      차 길 전체를 한 층으로 덮으면 25 cm 칸이 되어 폭 25 cm 바퀴 자국이 뭉개지므로 두 층으로 나눴다. 필요하면 중간 단계 (예: 로봇 둘레 30 m를 10 cm)를 더한다.
    - **차 늦음은 지도 크기 탓이 아니었다**: 넓은 지도에서 차 늦음이 0.15 ~ 1.8초로 커졌지만, 같은 부하에서 좁은 지도도 1.16 / 1.49초였다.
      그때 chrome 탭 하나가 CPU를 계속 약 43 ~ 60 % 썼다. 차 프로세스는 Chrono 계산만으로 실시간의 약 70 %를 쓰고 (프로파일: 42초 중 `DoStepDynamics` 약 29초, Python 일 4 ~ 5초)
      스레드가 2개라 여유가 조금만 줄어도 밀린다 (업데이트 창 때와 같다). 진단용으로 환경 변수 `VEHICLE_PEER_PROFILE=<폴더>`를 주면 차마다 cProfile 결과 (`<차>.prof`)를 남긴다.
  - **한계**:
    - ~~로봇 시뮬레이터가 실시간보다 느리다~~ (0.71 ~ 0.74배, 렌더 스트림 `--ros2`를 켜면 0.66배. 끝날 무렵 로봇 시각이 차보다 15 ~ 22초 뒤처졌다).
      2026-11-17에 풀렸다: 원인은 LiDAR 광선 계산이었다 (센서 절 "지형 광선을 직접 계산"). 지금 이 시나리오는 1.0배, 로봇 늦음 최대 0.086초 (`--ros2`도 1.0배, 0.093초),
      차 늦음 최대 0.07 / 0.14초. 로봇만 최대 속도로 돌리면 3.22배 (42초 시나리오를 13.0초에)다. 화면에서 차와 로봇의 시각도 이제 거의 같다.
    - ~~제동한 차가 옆으로 조금씩 밀린다~~ (30초에 6 ~ 24 cm). 2026-11-22에 풀렸다 (아래 "제동한 차가 밀리는 원인").
    - **제동한 차가 밀리는 원인** (2026-11-22, `conformance/probe_brake_creep.py`, chrono 환경): 차 프로세스의 `Car`로 차 한 대를 10 m 달리고 제동한 뒤 30초 세워 두었다.
      - **단단한 평지에서 브레이크를 건 차가 뒤로 굴렀다** (30초에 6.2 m, −0.26 m/s로 꾸준히, 방향 3.4° 돌아감). 1단 기어인 채로 엔진이 −5 ~ −6 Nm (엔진 브레이크)를 내고,
        기본 브레이크 (`BrakeType_SIMPLE`)가 선 바퀴를 붙잡지 못한다. 흙 위에서는 흙 저항이 대부분 막아 떨며 수 cm 밀렸고 (속도 ±0.1 m/s), **떠는 동안 자국을 1 cm 더 팠다**.
      - 고친 것: 브레이크 잠금 (`EnableBrakeLocking`, 바퀴가 거의 서면 브레이크가 고정한다). 차 설정 `brake_lock` (기본 켬).
      - **풀어 간 순서**:
        1. **증상 정리**: 끝에 닿아 제동하고 선 차가 30초에 6 ~ 24 cm 옆으로 밀리고, 속도가 ±0.1 m/s로 떨렸다 (차 위치 기록 `track`).
        2. **문제를 떼어 내기**: 맵 서버, 고스트, 다른 차, 로봇을 모두 빼고 차 한 대만 돌리는 시험을 만들었다. 차 프로세스의 `Car`를 그대로 써서 같은 차를 잰다.
           10 m 달리고 제동해 30초 세워 두고, 선 뒤 2초부터 움직인 양 (앞뒤, 옆, 높이, 방향), 속도 떨림, 바퀴 회전을 본다.
        3. **땅을 바꿔 원인 가르기**: SCM 흙과 단단한 평지 (RigidTerrain)를 비교했다. 흙 탓이라면 평지에서는 안 밀려야 하는데, 평지에서 오히려 **뒤로 6.2 m**를 굴렀다.
           그래서 흙이 아니라 차 쪽 (구동계, 브레이크)이 원인이고, 흙은 그 힘을 대부분 막아 수 cm로 줄여 보였던 것이다.
        4. **바퀴를 돌리는 힘 찾기**: 서 있는 동안 기어와 엔진을 기록했다. 1단 기어인 채로 엔진이 −5 ~ −6 Nm를 냈고 바퀴가 1.2 rad/s 안팎으로 돌았다.
           스로틀이 0이어도 엔진이 바퀴에 걸려 있고, 기본 브레이크 (`BrakeType_SIMPLE`)가 선 바퀴를 붙잡지 못한다.
        5. **고침 후보 비교** (평지): 브레이크 방식 `SHAFTS` (3.9 cm), 브레이크 잠금 (0.2 cm), 변속기 중립 (Python에서 부를 수 없어 실패). 가장 작은 잠금을 골랐다.
        6. **흙에서 확인**: 단단한 흙과 무른 흙에서도 잠금이 밀림과 떨림을 없앴고, 떨며 자국을 더 파던 것 (0.9 ~ 1.35 cm)도 0.1 cm 아래로 줄었다. 끝에 닿는 시각이 같아 달리는 동작은 그대로다.
        7. **시나리오에서 확인**: `two_cars_map` (끝에 서서 26초)과 양보 시나리오 `two_cars_yield` (서 있다가 다시 출발)로, 실제 운용에서 밀림이 사라지고 출발도 막히지 않는 것을 봤다.
        8. **범위 정하기**: 차 프로세스만 고쳤다. 같은 프로세스 Chrono와 시험 정답 계산은 바꾸면 예전 결과와 비교할 수 없게 되므로 따로 한다.

        | 땅 | 고침 | 30초 움직임 (앞뒤 / 옆) | 속도 떨림 | 더 가라앉음 |
        |---|---|---|---|---|
        | 단단한 평지 | 없음 | **−620** / −18 cm | 0.31 m/s | 0 |
        | 단단한 평지 | 브레이크 방식 `SHAFTS` | −3.9 / 0 cm | 0.011 | 0 |
        | 단단한 평지 | **잠금** | 0.2 / 0.2 cm | 0.0006 | 0 |
        | SCM 단단한 흙 (5e6) | 없음 | −4.7 / +1.0 cm (옆이 앞뒤, 차는 +y로 달림) | 0.13 | 0.90 cm |
        | SCM 단단한 흙 | **잠금** | −0.4 / +0.3 cm | 0.0007 | 0.04 cm |
        | SCM 무른 흙 (1e6) | 없음 | −0.8 / −3.0 cm | 0.10 | 1.35 cm |
        | SCM 무른 흙 | **잠금** | −0.4 / +0.5 cm | 0.003 | 0.09 cm |

        변속기 중립은 Python에서 자동 변속기로 바꿔 부를 수 없어 시험하지 못했다. 달리는 동작은 그대로다 (끝에 닿는 시각이 같다).
      - 시나리오 (`two_cars_map`, 끝에 서서 약 26초): 서 있는 동안 car_a +6.3 / −3.3 cm, car_b +11.1 / −5.7 cm, 높이 −1 cm, 속도 떨림 0.16 m/s였던 것이
        잠금 뒤 1.3 cm 이하, 높이 −0.14 cm 이하, 0.005 m/s 이하가 됐다. 양보 (`two_cars_yield`)도 그대로다: 9.05초 서 있는 동안 0.1 cm, 출발 0.4초 뒤 1.9 m/s, 0.8초 뒤 2.9 m/s.
      - 남은 것: 같은 프로세스 Chrono (`cosim/chrono_server.py`)와 시험 스크립트 (`probe_peer`, `probe_two_chrono`의 정답 계산 등)는 아직 기본 브레이크다.
        바꾸면 시험의 정답과 예전 결과가 달라지므로 따로 한다 (정답에서 끝에 선 앞 차도 떨며 자국을 팠을 수 있다).
    - ~~로봇 LiDAR에는 지형만 보인다~~ (2026-11-18 정리, 같은 날 풀림: 아래 "로봇 LiDAR에 차 보이기"). 풀기 전 상태: `vehicles` 차 시나리오에서 로봇 LiDAR 장면에는 지형 높이 지도만 있었다.
      - 보이는 것: 지형. 맵 서버로 들어온 바퀴 자국도 지형의 일부라 보이고, 보행기가 자국 벽과 바닥을 피하거나 골라 디딘다.
      - 빠지는 것: 로봇 자신 (일부러 뺀다)과 **별도 프로세스의 HMMWV**. 센서 장면은 로봇 시뮬레이터가 시작할 때 한 번 만드는데, 그때는 차가 준비되기 전이라 장면 목록에 차가 없다.
      - 같은 프로세스 Chrono 시나리오 (`vehicle_crossing` 등)는 시작할 때 이미 차가 장면 목록에 있어 HMMWV가 보인다 (`test_lidar`가 HMMWV 점 100개 넘게 확인. 점 표시 label: 지형 0, 다른 물체 1).
      - 그래서 `two_cars_walk`에서 car_b가 로봇 앞 2.3 m를 지나갈 때도 점군에 차가 없다. 보행기에게는 빈 땅 위에 자국만 갑자기 생기는 셈이다. 고칠 일: "로봇 LiDAR에 차 보이기".
    - **로봇 LiDAR에 차 보이기** (2026-11-18): 차가 모두 준비되면 러너가 `sim.attach_fleet(fleet)`을 불러 센서 장면을 차 바디까지 넣어 다시 만든다 (시각 0 전).
      센서 장면의 차 위치는 렌더 스트림과 같은 출처 (차가 50 Hz로 보내는 최신 위치, `Simulation.render_source`)에서 온다.
      - 결과 (`two_cars_walk`): 241프레임 모두에 차 점 (label 1)이 있고 합계 24,235개, 모두 그 시각 차 위치 3 m 안이다. car_a는 로봇 앞을 지나는 5초쯤
        (한 프레임 423개), car_b는 10초쯤 (428개)에 가장 많다. 실시간 1.0배, 차 늦음 0.03초, 로봇 7.15 m, 넘어지지 않음.
      - **보행기에 미친 영향**: 없었다. 18초까지 로봇 위치가 차가 안 보일 때와 mm까지 같다 (뒤의 몇 mm는 실시간이라 자국이 생기는 시각이 조금씩 달라서).
        보행기의 지형 지도 (`control/terrain_map.py`, 로봇 둘레 4 m x 4 m, 4 cm 칸)는 점 표시 없이 높이만 받아 칸마다 평균 높이를 넣고, 4 cm 넘게 다르면 새 값으로 바꾼다.
        그래서 차 옆면 점이 들어온 칸은 잠시 "높은 땅"이 되고 차가 떠난 뒤 땅이 보이면 돌아온다. car_b가 가장 가까울 때도 차 옆면이 로봇에서 약 1.2 m라 발 디딜 후보 밖이었던 것으로 보인다.
        차가 발 앞을 막는 시나리오에서는 보행기가 차를 벽으로 보고 멈추거나 돌아가야 한다 (시험하지 않음).
      - LiDAR 비용: 스캔 1회 19.5 ms (주기 100 ms의 약 20 %). 차 메쉬 광선 (`mj_multiRay`) 7.6 ms, 지형 광선 11.6 ms (자국이 생겨 지형 높이 범위가 넓어져 평평할 때 4.8 ms보다 늘었다).
        제어 한 주기 평균 11.8 ms (주기 20 ms).
      - 시험: lidar, render_stream, cosim, perception 통과.
    - 실행 중에 차를 더 넣을 수 없다 (모두 시작 때 뜬다). 실시간이라 결과가 비트 단위로 재현되지 않는다.
  - **확인** (일반 터미널, mj_ros, 약 1분):
    ```
    cd ~/physics_ai_test && conda activate mj_ros && export ROS_DOMAIN_ID=77
    python -m sim.runner scenarios/two_cars_map.yaml                                          # 단단한 흙
    python -m sim.runner scenarios/two_cars_map.yaml --set vehicles.soil.bekker_kphi=1.0e6    # 무른 흙
    python -m sim.runner scenarios/two_cars_map.yaml --godot                                  # 화면: HMMWV 두 대가 지나가고 로봇 뒤 (y -8)에서 X자로 갈라지는 자국이 생긴다 (F로 카메라 따라가기 끄고 휠로 멀리)
    ```
    - 끝의 MOP `vehicles`: 차마다 `max_lag_s` (0.2 안팎이면 좋음), `state: 'stop'` (끝까지 감), `hash_mismatch: 0`.
    - 차별 기록: 실행 폴더 `vehicles/car_a.json` (0.2초마다 위치와 그 순간 늦음: `track_columns` t, x, y, z, speed, lag. 고스트 통계, 지도 대조), `vehicles/car_a.log`.
    - 화면 없이 차 위치 보기: 위 명령을 `--ros2`로 돌리는 동안 다른 터미널 (같은 `ROS_DOMAIN_ID`)에서 `python -m viz.watch_vehicles`. 1초마다 `{'car_a_Chassis_body': (x, y, z), ...}`가 나온다. y가 1초에 약 3씩 늘어 car_a는 약 26.7, car_b는 약 14.9에서 멈추고, x는 3 안팎, z (차체 높이)는 0.53 ~ 0.56이면 정상이다.
- **늦게 붙기** (2026-11-14, `python conformance/probe_two_chrono.py --spread 11.8 11.9 12.0 12.1 12.2 --delay 1 --fast --pace 1 --hz 100 --catchup 1 --cases join3 join20`, mj_ros, 약 35분. 짧게는 `--cases join20`만 약 15분):
  다른 차가 이미 달렸거나 다 달린 뒤에 새 차 프로세스가 맵 서버에 붙어도, **지난 궤적을 받아 고스트로 먼저 눌러 다짐을 만든 뒤 출발하면 정답과 맞는다.** 단 먼저 누르기는 1배 빠르기여야 한다 (4배는 단단한 흙에서 지도가 0.4 cm 치우친다). 앞 차는 더 이상 뒤 차를 기다리지 않는다.
  - **맵 서버**: 받은 궤적 메시지를 모두 저장한다 (`sim/map_server_node.py`, 최대 200 MB. 100 Hz에 차 한 대 약 40 KB/s라 약 80분 분량. 넘치면 오래된 것부터 버리고 버린 수를 알려 준다). 붙은 차가 `traj_history`를 요청하면 붙은 순간까지의 궤적을 한꺼번에 준다. 지도 스냅샷 (높이)은 원래대로 붙을 때 받는다.
  - **맵 클라이언트**: `fetch_traj_history()` (`sim/map_client.py`)가 지난 궤적을 받아 받은 궤적 목록 앞에 붙인다. 자기 궤적은 뺀다.
  - **늦게 붙은 뒤 차의 순서**:
    1. 붙자마자 지난 궤적을 받는다.
    2. 브레이크를 건 채 고스트 바퀴로 그 궤적을 처음부터 시간 순서대로 재생해 자기 SCM을 누른다 (먼저 누르기).
    3. 재생 위치가 받은 궤적의 끝에 닿으면 출발한다. 앞 차가 이미 끝났으면 (join20) 앞 차 궤적의 끝까지, 아직 달리고 있으면 (join3) "앞 차의 지금 − 지연"까지 재생하고 출발한다. 출발한 뒤에는 원래처럼 지연을 두고 실시간으로 따라 재생한다.
    - "따라잡는다"는 것은 공간에서 고스트가 앞 차에 닿는다는 뜻이 아니라, **재생 시각이 받은 궤적의 끝에 닿는다**는 뜻이다. 출발하는 순간 고스트는 앞 차가 지연 1초 전에 있던 자리 (join20이면 앞 차가 멈춘 자리)에 있고, 뒤 차 몸체는 그동안 출발점에 서 있다.
  - **명령의 인자**:

    | 인자 | 뜻 |
    |---|---|
    | `--spread 11.8 ... 12.2` | 앞 차와 뒤 차의 출발 간격 (m) 다섯 가지. 무른 흙은 출발 위치가 조금만 달라도 결과가 크게 갈리므로, 정답끼리의 차이 (정답 범위)를 먼저 보고 두 프로세스 결과가 그 안에 드는지 본다 |
    | `--delay 1` | 앞 차 궤적을 1초 늦게 재생한다 (네트워크 지연 흉내) |
    | `--fast` | 차 프로세스 SCM의 계산 영역을 바퀴 둘레로 줄이고 스레드 2개를 쓴다. 실제 시간 1배로 돌리는 데 필요하다. 정답 계산은 그대로 |
    | `--pace 1` | 두 프로세스를 실제 시간 1배로 돌린다. 뒤 차는 궤적을 기다리지 않는다 |
    | `--hz 100` | 앞 차가 바퀴 궤적을 1초에 100번 보낸다 (운용 권장값, 코드 기본값은 25) |
    | `--catchup 1` | 밀린 궤적의 재생 빠르기 (기본 4). 늦게 붙을 때는 1로 둔다. 지난 궤적 15초 분량이면 15초 동안 서서 누른다 |
    | `--cases join3 join20` | 앞 차가 출발하고 3초 / 20초 뒤에 뒤 차 프로세스를 띄운다. join3은 앞 차가 아직 달리는 중, join20은 앞 차가 끝난 뒤다. `join` 경우는 앞 차가 뒤 차를 기다리지 않는다 (`--no-wait`), 뒤 차는 지난 궤적을 받는다 (`--late`) |
    | (`--kphi` 없음) | 단단한 흙 (5e6)과 무른 흙 (1e6)을 둘 다 잰다 |

  - **앞 차는 끝에 닿으면 프로세스가 끝난다**: y = −14 m에서 출발해 y = 26 m를 지나면 (40 m, 약 14.5초) 마지막 자국과 "궤적 끝" 표시를 보내고 닫힌다. 정지 상태를 계속 보내지 않는다. 그 뒤로도 맵 서버에는 자국 높이와 저장된 궤적이 남는다. 뒤 차는 "궤적 끝"을 받으면 고스트 바퀴를 땅에서 치운다.
    - **정답과 다른 점**: 정답 (SCM 하나)에서는 앞 차가 끝 지점을 지나면 브레이크를 걸고 그 자리에 서서 흙을 계속 누른다 (`probe_scm_two_hmmwv.py` `step_in`). 두 프로세스에서는 앞 차가 사라지므로 이 누름이 없다. 앞 차가 서는 곳 (y 26 m 너머)은 비교 구간 밖이고 뒤 차도 거기까지 가지 않아 결과에는 영향이 없다. 실제 운용에서는 서 있는 차도 흙을 누르고 다른 차가 그 옆을 지날 수 있으므로, 멈춘 뒤에도 "같은 자리에 서 있음"을 짧게 알리는 방법이 필요하다 (남은 일).
  - **비교하는 것**: 출력의 "지도"는 맵 서버가 들고 있는 전역 높이 지도 (땅을 격자 칸으로 나눠 칸마다 흙 높이를 적은 것)다. 앞 차는 자기 SCM에서 파인 칸을 0.2초마다 쓰고, 뒤 차는 지도보다 1 mm 넘게 더 파인 칸을 쓰고, 맵 서버는 칸마다 더 낮은 값을 남긴다 (`dig`). 끝나면 뒤 차가 받은 최종 지도를 저장한다 (`rear_{간격}.npz`의 `final_map`). 로봇이나 렌더러가 보는 것이 이 지도다.
    - **정답은 지도가 아니라 SCM 메모리에 있다**: 정답은 별도 프로세스 하나가 차 두 대를 SCM 하나에서 계산하고, 맵 서버에 연결하지 않는다. 끝나면 SCM의 바뀐 노드 높이 (`GetModifiedNodes`)를 꺼내 `truth_{간격}.npz`에 저장한다. 실행이 다 끝난 뒤 두 파일을 읽어, SCM 노드 간격과 지도 칸 크기가 같으므로 같은 위치끼리 짝지어 비교 구간 안 칸의 `정답 − 지도`를 구한다. 두 프로세스의 앞 차와 뒤 차도 각자 SCM 메모리에 자기 흙을 갖지만, 비교에는 모두가 보는 공용 사본인 지도를 쓴다.
    - 출력의 |평균|은 칸마다 차이 크기의 평균 (자국 모양), 평균은 부호를 살린 평균 (한쪽 치우침), 궤적은 뒤 차 옆 위치 차이 RMS다. "뒤 차 기록" (추가 침하, 바퀴 높이 spindle, 스로틀, 옆 위치, 속도)은 차가 똑같이 달렸는지 본다.
  - **서 있던 시간도 정답과 같게**: 처음에는 정답에서 뒤 차를 "앞 차 시각 + 지연"까지 세웠는데, 두 프로세스의 뒤 차는 먼저 누르기에 걸린 시간만 서 있어서 비교가 맞지 않았다. 무른 흙 직선 따라가기는 **서 있던 시간만으로도 결과가 갈린다** (한 프로세스, 같은 간격: 0초 옆 위치 0.9 cm, 바퀴 높이 30.50 cm / 1초 −41.5, 35.65 / 5초 70.9, 36.36 / 15초 1.3, 30.54). 그래서 정답도 뒤 차가 실제로 서 있던 시간만큼 세운다 (`--hold`, 뒤 차 결과 파일의 `hold`).
  - **결과** (출발 간격 5가지, 실시간 1배, 늦음 최대 0.4초):

    | 경우 | 지난 궤적 | 먼저 누르기 (실제 시간) | 단단한 흙: 지도 − 정답 평균 (정답끼리) | 무른 흙 | 결과 |
    |---|---|---|---|---|---|
    | join3, 4배 | 약 290개 (2.9초 분량) | 0.6 ~ 0.7초 | −0.05 ~ +0.15 cm (−0.20 ~ +0.19) | 정답 범위 안 | 맞음 |
    | join20, 4배 | 1445 ~ 1503개 (14 ~ 15초 분량) | 3.6 ~ 3.7초 | **+0.33 ~ +0.51 cm** (−0.16 ~ +0.12), 추가 침하 +0.02 cm | 추가 침하 최대 4.0 cm (정답 최대 2.5), 지도 평균 최대 +4.2 cm | 치우침 |
    | **join20, 1배** | 1445 ~ 1503개 | **14.4 ~ 15.0초** | **−0.26 ~ +0.08 cm** (−0.22 ~ +0.19), 추가 침하 0.742 ~ 0.804 (정답 0.709 ~ 0.824) | 추가 침하 0.68 ~ 3.58 (정답 0.07 ~ 3.61), 칸별 1.9 ~ 7.7 cm (정답끼리 4.8 ~ 8.0) | 맞음 |

    단단한 흙 join20 1배의 −0.26은 정답 범위 끝 (−0.22)보다 0.04 cm 크지만 출발 위치 하나뿐이다. 무른 흙은 정답끼리도 옆 궤적이 8 ~ 99 cm 갈리므로 범위 안에 드는 것까지만 말할 수 있다.
  - **4배가 틀어지는 이유 (짐작)**: 4배로 재생하면 고스트 바퀴가 한 스텝에 4배 멀리 움직여, 흙이 다져지는 모양이 앞 차 때와 조금 달라진다. join3 (2.9초 분량)과 지금까지의 따라잡기 (끊긴 몇 초)는 빨리 누른 양이 적어 드러나지 않았던 것으로 본다.
  - **대가와 남은 것**: 1배로 누르면 지난 궤적 길이만큼 기다린다 (15초 분량이면 15초). 길어지면 **자기가 갈 길 근처의 궤적만** 누르는 방법이 필요하다 (만들지 않았다). 2배 정도면 되는지는 재지 않았다. 코드 기본 `--catchup`은 예전 측정 재현을 위해 4로 두었으므로 늦게 붙을 때는 `--catchup 1`을 준다. 멈춘 차의 "서 있음" 알리기도 남았다.
- **궤적 빈도 정하기** (2026-11-11, `python conformance/probe_two_chrono.py --spread 11.8 11.9 12.0 12.1 12.2 --delay 1 --fast --pace 1 --hz 100 --outage-at 4 --cases base drop0.5 out0.5 out2 stall2 late2.5 late3`, 약 25분. 짧게는 `--spread 12.0 12.1 --delay 1 --kphi 1e6 --cases base --fast --pace 1 --hz 100`으로 약 3분):
  곡선의 무른 흙에는 100 Hz가 필요했다 (아래 "곡선을 두 프로세스로"). 직선도 100 Hz로 다시 재 25 Hz와 비교했다. **운용 권장값은 100 Hz로 정한다.** 직선 결과가 25 Hz와 같고, 실시간 여유도 충분하다.

  | 직선, 1배속, 바퀴 높이 (cm) | 단단한 흙 25 Hz | 100 Hz | 무른 흙 25 Hz | 100 Hz |
  |---|---|---|---|---|
  | **정답** | 40.98 ~ 41.02 | | 30.50 ~ 30.52 | |
  | 정상 | 40.98 ~ 41.09 | 40.98 ~ 41.08 | 30.51 ~ 30.53 | 30.50 ~ 30.53 |
  | 프레임 50 % 빠짐 | 40.99 ~ 41.08 | 40.98 ~ 41.08 | 30.52 ~ 30.55 | 30.50 ~ 30.52 |
  | 2초 끊김 후 몰려 옴 | 40.99 ~ 41.01 | 40.97 ~ 41.02 | 30.51 ~ 30.53 | 30.50 ~ 30.52 |
  | 2.5초 늦음 | 40.97 ~ 41.01 | 40.98 ~ 41.08 | 30.51 ~ 30.52 | 30.51 ~ 30.53 |
  | **3초 늦음** | **41.50 ~ 41.56** | **41.55 ~ 41.56** | **32.29 ~ 32.48** | **32.24 ~ 32.39** |
  | **2초 끊김, 사라짐** | **41.24 ~ 41.30** | **41.15 ~ 41.25** | **31.05 ~ 31.16** | **31.07 ~ 31.17** |

  - **결과가 같다**: 추가 침하와 지도 차이도 25 Hz와 같은 범위다. 단단한 흙 정상 조건에서 약 0.05 cm 넘치는 값도 그대로다. 한계도 같다 (2.5초까지 맞고 3초부터 깨진다).
  - **실시간 여유** (뒤 차가 0.5초마다 빠르기를 기록한다. 결과 줄 끝에 나온다): 75번 실행 모두 가장 느린 0.5초 구간이 0.94배 이상이고 0.9배 아래로 떨어진 구간은 없다. 가장 늦어진 정도는 최대 35 ms, 비교 구간 안에서는 최대 28 ms다. 무른 흙 곡선 100 Hz도 다시 돌려 최대 26 ms였다.
  - **앞서 본 200 ~ 350 ms 늦음은 다시 나타나지 않았다** (아래 "곡선을 두 프로세스로"). 그때 PC가 다른 일로 바빴을 수 있지만 확인할 방법은 없다. 짧은 확인 실행에서 233 ms가 한 번 나왔는데, 비교 구간이 끝난 뒤 앞 차가 마무리 작업 (지도 해시 검사 등)을 하던 때 (뒤 차 y 14.5 m)였다. 그래서 비교 구간 안의 늦음을 따로 출력한다.
  - **코드 기본값은 25 Hz로 둔다.** README의 예전 측정 명령은 `--hz` 없이 25 Hz로 돌아 해시까지 재현되는데, 기본값을 바꾸면 그 명령이 다른 결과를 낸다. 새로 재는 명령에는 `--hz 100`을 붙인다.
  - **2.5초 늦음의 고스트 쉼**: 100 Hz에서 1165 ~ 1429 스텝으로 25 Hz (약 800 스텝)보다 길다. 처음에 늦추지 않고 보내는 프레임 두 개가 100 Hz에서는 0.02초 분량뿐이라 출발 직후 기다리는 시간이 길어진 것으로 본다. 뒤 차가 비교 구간에 들어가기 전이라 결과에는 영향이 없다.
  - **조건과 한계**: 3 m/s, 간격 12 m, 한 방향, 이 PC. 100 Hz는 차 한 대 약 40 KB/s다. 단단한 흙 곡선의 끊김 후 몰려 옴은 25 Hz로만 쟀다.
- **곡선을 두 프로세스로** (2026-11-03, `python conformance/probe_two_chrono.py --route curve --spread 11.8 11.9 12.0 12.1 12.2 --delay 1 --fast --pace 1 --outage-at 4 --hz 100 --kphi 1e6 --cases base stall2 late2.5`, 약 8분. 빈도 비교는 `--hz 25`와 `--hz 100`으로 `--cases base`만 각각 약 8분. 단일 프로세스 빈도 비교는 chrono 환경에서 `python conformance/probe_ghost_hz.py --route curve --kphi 1e6 --gaps 11.8 12.1`, 약 4분):
  S자 길 (진폭 1 m, 파장 16 m, SCM 폭 8 m)을 두 프로세스와 1배속으로 돌렸다 (`--route curve`). **곡선도 되지만, 무른 흙에서는 궤적을 25 Hz가 아니라 100 Hz로 보내야 한다.**

  | 무른 흙 곡선 (출발 위치 5가지) | 지도 \|평균\| (cm) | 뒤 차 궤적 차이 (cm) | 구간 끝 옆 위치 (cm) | 바퀴 높이 (cm) |
  |---|---|---|---|---|
  | **정답끼리** | 0.59 ~ 2.74 | 1.4 ~ 10.9 | −4.6 ~ −2.9 | 33.16 ~ 33.34 |
  | 25 Hz | 1.06 ~ 4.17 | **3.4 ~ 21.7** | **−8.3 ~ 35.5** | **33.24 ~ 34.10** |
  | **100 Hz** | 0.25 ~ 2.04 | 0.5 ~ 7.6 | −3.7 ~ −3.3 | 33.19 ~ 33.32 |
  | 100 Hz, 2초 끊김 후 몰려 옴 | 0.32 ~ 2.02 | 0.7 ~ 7.4 | −3.6 ~ −3.4 | 33.21 ~ 33.37 |
  | 100 Hz, 2.5초 늦음 | 0.40 ~ 2.22 | 1.0 ~ 8.0 | −3.6 ~ −3.5 | 33.21 ~ 33.24 |

  100 Hz의 추가 침하 상한만 3.07 cm로 정답 (2.96 ~ 3.03 cm)보다 0.04 cm 높다.

  - **원인 찾기**:
    1. 예전 설정 (활성 영역 그대로, 0.4배속, 기다리는 방식, 지연 0.2초)에서도 같은 출발 위치 (11.8 m)가 같은 만큼 벗어난다 (궤적 차이 22.7, 22.0, 21.7 cm). 영역 축소나 실시간 실행 탓이 아니다.
    2. 같은 출발 위치에서 정답에 1e-20 m 교란만 주면 0.6 ~ 0.9 cm만 갈린다. 흔들림이 아니다.
    3. 고스트 모양은 실제 타이어와 같다 (둘 다 반지름 0.467 m, 폭 0.254 m 원통. 안쪽 0.268 m 원통은 휠이라 이 깊이에서는 흙에 닿지 않는다).
    4. 단일 프로세스에서 재생 빈도만 바꾸면 갈린다 (뒤 차 옆 궤적 차이 RMS, 같은 출발 위치의 정답과):

       | 간격 | 500 Hz | 100 Hz | 50 Hz | 25 Hz |
       |---|---|---|---|---|
       | 11.8 m | 2.6 cm | 3.5 cm | 5.5 cm | **23.4 cm** |
       | 12.1 m | 6.9 cm | 6.9 cm | 3.7 cm | **13.3 cm** |

    5. 25 Hz 사이를 직선으로 이으면 위치 오차는 RMS 0.24 mm로 작지만, 바퀴 상하 속도 오차는 RMS 4.7 cm/s (최대 1.3 m/s), 회전 속도 오차는 약 0.1 rad/s다. SCM은 접촉점 속도로 미끄럼과 감쇠를 계산하므로 이것이 자국을 틀어지게 하는 것으로 본다 (추정이다. 속도만 따로 바꿔 보지는 않았다).
  - **매 스텝 재생해도 남는 차이**: 500 Hz도 정답과 2.6 ~ 6.9 cm 다르다. 같은 출발의 1e-20 m 교란 (0.6 ~ 0.9 cm)보다 크지만 출발 위치 사이의 차이 (1.4 ~ 10.9 cm) 안이다.
  - **단단한 흙 곡선**: 정답끼리 거의 갈리지 않는다 (궤적 차이 0.0 ~ 0.1 cm, 지도 \|평균\| 0.04 ~ 0.07 cm). 정상 조건은 25 Hz와 100 Hz 모두 정답과 맞는다 (추가 침하 0.84 ~ 0.85, 정답 0.85 cm. 바퀴 높이 41.656 ~ 41.658, 정답 41.655 ~ 41.657 cm). 흔들림이 작아 작은 차이까지 보이는 조건인데, **지도에 −0.04 cm 치우침이 출발 위치 5가지 모두에서 같게 나온다** (100 Hz −0.041 ~ −0.044, 정답끼리 +0.000 ~ +0.006 cm). 그동안 원인을 몰랐던 0.04 cm 치우침이다.
  - **단단한 흙 곡선의 끊김과 늦음 (25 Hz만)**: 0.5초 끊김, 프레임 50 % 빠짐, 2초 늦음은 정답과 맞는다. 2.5초 늦음은 출발 위치 하나에서 고스트 일부가 숨겨지고 (3 ~ 6 %) 구간 끝 옆 위치가 −8.2 cm로 정답 (−4.3 ~ −4.2 cm)을 벗어난다. 한계에 가깝다. 3초 늦음과 2초 끊김 (사라짐)은 깨진다. **2초 끊김 후 몰려 옴은 다 맞지는 않는다**: 끊긴 구간 바퀴 높이 41.76 cm (정답 41.69 ~ 41.70 cm), 뒤 차 궤적 차이 4.5 cm (정답끼리 0.0 ~ 0.1 cm), 지도 평균 −0.20 cm. 직선에서는 흔들림에 묻혀 안 보이던 차이일 수 있다. 100 Hz와 따라잡기 배수 1배로는 재지 않았다.
  - **실시간 여유가 줄었다**: 무른 흙 100 Hz에서 배속 늦음이 최대 200 ~ 350 ms다 (25 Hz는 대부분 수십 ms, 한 번 246 ms. 단단한 흙 100 Hz는 약 25 ms). 버퍼 1초보다 작아 결과에는 영향이 없었다. 100 Hz는 차 한 대 약 40 KB/s다 (25 Hz의 4배).
  - **Real time factor** (기다리지 않게 `--pace 100`으로, 곡선, 출발 위치 2가지. 실행 전체의 평균이고, 결과 줄 끝에 "빠르기"로 나온다):

    | 곡선 | 앞 차 | 뒤 차 |
    |---|---|---|
    | 무른 흙, 25 Hz | 1.56 ~ 1.58배 | 1.15배 |
    | **무른 흙, 100 Hz** | 1.49배 | **1.10 ~ 1.13배** |
    | 단단한 흙, 100 Hz | 1.57배 | 1.22 ~ 1.23배 |

    100 Hz 자체의 비용은 작다 (1.15 -> 1.10 ~ 1.13배). 무른 흙이 느린 것은 바퀴가 깊이 빠져 레이 캐스팅에서 맞는 칸이 많기 때문이다 (맞은 칸 처리가 레이 하나보다 비싸다). 통신 없이 뒤 차만 재면 1.40배 (직선, 무른 흙)였는데, 지도 쓰기와 궤적 받기, 곡선의 넓은 지도가 더해져 내려온다 (각각을 나눠 재지는 않았다). 평균이 1.1배여도 순간적으로 1배 아래인 구간이 있어, 위의 늦음이 생겼다가 따라잡는 것으로 보인다. 여유는 약 10 %다.
  - **조건과 한계**: 3 m/s, 간격 12 m, 한 방향. 기본 빈도는 아직 25 Hz다 (직선을 100 Hz 실시간으로 다시 재지 않았다). 속도 변화 길은 뒤 차를 세워 두는 조건이라 두 프로세스로 돌리지 않았다.
- **실시간: 활성 영역 줄이기** (2026-11-02, `python conformance/probe_two_chrono.py --spread 11.8 11.9 12.0 12.1 12.2 --delay 1 --fast --pace 1 --outage-at 4 --cases base drop0.5 out0.5 out2 stall2 late1.6 late2.5 late3`, 약 30분. 짧게는 `--spread 12.0 12.1 --delay 1 --kphi 1e6 --cases base --fast --pace 1`로 약 3분. 빠르기만은 `conformance/probe_rear_speed.py`):
  **두 프로세스가 이 PC에서 실제 1배속으로 돌고, 정상 조건의 결과가 정답 범위와 거의 같다.** 뒤 차가 느렸던 원인은 SCM 레이 검사다. SCM은 활성 영역의 칸마다 바퀴에 닿는지 레이로 검사하는데, 차 전체 넓이(5 × 3 m)를 검사해 레이 8381개 중 맞는 것은 540개뿐이었다. 그래서 `--fast`는 차는 바퀴마다 (1.1 × 0.5 m), 고스트도 작게 (1.1 × 0.4 m) 검사한다. 앞 차는 스레드 1개, 뒤 차는 2개 (`--threads`)를 쓴다. 기본값과 정답 계산은 그대로다.

  | 고스트 포함, 뒤 차만 단독 (통신 없음) | 레이 수 | 스텝 시간 | 빠르기 |
  |---|---|---|---|
  | 이전 (차 전체) | 8381 | 3.4 ms | 0.58배 |
  | 바퀴별 + 작은 고스트 | 2124 | 2.1 ms | 0.97배 |
  | 여기에 스레드 2개 | 2124 | 1.4 ms | **1.40배** |
  | 스레드 3개, 4개 | 2124 | 1.4, 1.3 ms | 1.43, 1.56배 |

  (같은 조건에서 차만이면 0.97 -> 1.75배. 차 전체 영역 그대로 스레드만 늘리면 2, 4, 6개에서 0.86, 1.12, 1.22배다.)

  | 1배속, 지연 버퍼 1초 | 단단한 흙: 추가 침하 (cm) | 바퀴 높이 (cm) | 무른 흙: 추가 침하 (cm) | 바퀴 높이 (cm) |
  |---|---|---|---|---|
  | **정답** | 0.75 ~ 0.82 | 40.98 ~ 41.02 | 3.55 ~ 3.63 | 30.50 ~ 30.52 |
  | 정상 | 0.70 ~ 0.81 | 40.98 ~ 41.09 | 3.54 ~ 3.59 | 30.51 ~ 30.53 |
  | 프레임 50 % 빠짐 | 0.71 ~ 0.83 | 40.99 ~ 41.08 | 3.51 ~ 3.59 | 30.52 ~ 30.55 |
  | 0.5초 끊김 | 0.79 ~ 0.80 | 40.98 ~ 41.00 | 3.56 ~ 3.62 | 30.51 ~ 30.53 |
  | 2초 끊김 후 몰려 옴 | 0.79 ~ 0.83 | 40.99 ~ 41.01 | 3.52 ~ 3.61 | 30.51 ~ 30.53 |
  | 1.6초 늦음 | 0.78 ~ 0.80 | 40.99 ~ 41.01 | 3.53 ~ 3.63 | 30.51 ~ 30.52 |
  | 2.5초 늦음 | 0.78 ~ 0.79 | 40.97 ~ 41.01 | 3.53 ~ 3.58 | 30.51 ~ 30.52 |
  | **3초 늦음** | **0.41 ~ 0.46** | **41.50 ~ 41.56** | **2.07 ~ 2.30** | **32.29 ~ 32.48** |
  | **2초 끊김, 사라짐** | **0.54 ~ 0.60** | **41.24 ~ 41.30** | **3.06 ~ 3.23** | **31.05 ~ 31.16** |

  - **실시간 여유**: 모든 실행에서 배속 늦음이 최대 24 ms이고, 재생 뒤에 도착한 프레임은 0이다. 무른 흙 정상 조건의 기록 해시가 0.4배속과 1배속에서 같다 (간격 12.0, 12.1 m). 실시간으로 돌려도 결과가 달라지지 않는다. 1.40배는 뒤 차만 잰 값이고, 두 프로세스의 실제 여유는 재지 않았다.
  - **한계는 그대로다.** 2.5초까지 맞고 3초부터 깨진다.
  - **영역을 줄여도 접촉을 놓치지 않는다.** 바퀴별 영역을 크게 (고스트 1.4 × 0.8, 바퀴 1.5 × 0.8 m) 한 것과 작게 한 것을 곡선과 직선에서 뒤 차가 y 약 25 m까지 가도록 비교하니, 맞은 칸 수가 모든 스텝에서 같고 위치 차이는 y 22 m 부근에서 처음 1e-16 m로 나타나 최대 0.000 cm다. 계산 순서에서 생기는 반올림 차이다. 처음에 "곡선 확인이 먼저"라고 미뤄 둔 것을 이것으로 했다.
  - **차 전체 영역과 바퀴별 영역은 처음에 1e-20 m 달라지고, 이것이 몇 cm로 불어난다** (직선 최대 5.3 cm, 곡선 최대 2.4 cm). 접촉을 놓친 것이 아니라 흔들림이다.
  - **단단한 흙의 옆 위치 문제는 정답 범위가 좁게 잡힌 탓으로 보인다.** 정답도 작은 영역으로 돌리면 (`--truth-fast`) 시작 차이는 1e-20 m뿐인데 범위가 크게 넓어진다.

    | 단단한 흙 | 정답 (기존 영역) | 정답 (작은 영역) | 두 프로세스 |
    |---|---|---|---|
    | 구간 끝 옆 위치 (cm) | 1.6 ~ 7.0 | **−5.9 ~ 6.8** | −6.0 ~ 7.6 |
    | 지도 \|평균\| (cm) | 0.17 ~ 0.70 | **0.24 ~ 2.01** | 0.55 ~ 0.81 |
    | 뒤 차 궤적 차이 RMS (cm) | 0.6 ~ 2.8 | **0.8 ~ 10.8** | 2.3 ~ 5.7 |

    정답 자체에 음수 쪽 길이 있는데 출발 위치 5가지로는 못 보고 있었다. 무른 흙은 거의 그대로다 (0.27 ~ 1.09 -> 0.26 ~ 1.07 cm). 앞으로 단단한 흙은 범위를 더 넓게 잡고 비교해야 한다.
  - **조금 넘치는 값**: 정답을 작은 영역으로 돌린 범위 (추가 침하 0.75 ~ 0.80, 바퀴 높이 40.98 ~ 41.03 cm)와 비교해도, 단단한 흙 정상 조건의 바퀴 높이 상한 (41.09 cm)과 추가 침하 하한 (0.70 cm)은 약 0.05 cm 벗어난다. 원인은 모른다. 뒤 차 스레드를 1개로 돌려도 비슷하므로 (41.08, 0.71 cm) 스레드 탓은 아니다.
  - **스레드**: 수가 같으면 다시 돌려도 해시가 같다 (2개, 4개 확인). 수를 바꾸면 해시가 달라진다.
  - **남은 비용**: 레이가 맞은 칸 처리가 크다 (맞은 칸당 약 1.4 µs, 맞지 않은 레이는 약 0.3 µs로 잰 값에서 어림). 바퀴 수와 맞은 칸 수에 비례하므로 고스트 바퀴가 늘면 다시 느려진다.
  - **조건과 한계**: 두 프로세스는 직선, 간격 12 m, 3 m/s, 한 방향만이다. 곡선은 단일 프로세스에서 영역 크기만 확인했다. 앞 차 + 뒤 차 2스레드 + 서버로 6코어 중 일부를 쓴다. 차가 늘거나 PC가 바쁘면 부족할 수 있다. `--fast` 없이 도는 경로는 해시로 다시 재지 않았고, 정답의 바퀴 높이와 최종 깊이가 표시 자리까지 같은 것만 확인했다.
- 급하지 않은 것: Godot에 한글 글꼴 넣기 (지금 화면 글자는 영어와 숫자만), 다른 PC 두뇌 + 지형 인지 실시간 실행의 결과 흔들림
  원인 조사 (위 실시간 코어 절), shm 두뇌에서도 지형 지도와 디딜 곳을 화면에 내보내기 (위 Godot 절).

## 검토 중인 아이디어 (결정 전)

(지금 없음. lockstep의 통계적 명령 지연은 2026-10-11 구현: 위 "통계적 명령 지연")

## 저사양을 고려해 의도적으로 뺀 것

- **UE5 / 카메라 센서**: GPU 드라이버가 없어 불가 (LiDAR는 CPU 레이캐스트로 구현). 렌더러는 포즈 스트림을 받는 얇은 클라이언트로 나중에 붙인다. 연동 계획과 추천 PC 제원은 [`docs/ue5_integration.md`](docs/ue5_integration.md).
- **MJX / 강화학습**: GPU 없이는 학습 처리량이 나오지 않음. 학습은 다른 장비에서 하고 ONNX 정책만 가져오는 구조로 간다.
- 그림자 끔, 뷰어 갱신 30 Hz 제한, 지형 20 m × 20 m @ 5 cm.

## 알려진 한계

- 트롯 보행기는 규칙 기반이라 요철에서 방위가 최대 약 18° 흔들리고 측방 이동이 남는다 (측방 위치 제어 없음).
- 지형 인지 트롯도 자국 안을 따라 걷기(hmmwv_follow)와 15 cm 자국에서는 자주 넘어진다 (위 지형 인지 보행 절).
- `sim.runner`의 실시간 루프는 Python이라 지터 보장이 없다. C++ 실시간 코어(`sim.rt_link`)도 시간 보장에는 시스템 설정이 더 필요하고, 이 PC에서는 실시간 HMMWV(Chrono)가 느려 세계를 자주 잠깐 멈춘다 (위 실시간 코어 절).
- 기본(단단한 지형)에서는 흙의 힘이 로봇 발에 돌아오지 않는다. 선택 기능 `foot_soil`을 켜면 침하·마찰·에너지·쟁기질 저항이 돌아온다. 무른 흙 결과의 절댓값은 쟁기질 비율에 민감하다 (위 `foot_soil` 절).
- 지형 갱신은 발 근처 셀을 보류하므로 로봇이 홈 위에 서 있으면 반영이 늦어진다 (의도된 동작).
- SCM 다짐 전달 시험(`conformance/probe_scm_*.py`)의 기준은 단일 SCM 결과다. 실측과 비교하지 않았고, 흙 매개변수(kphi 5e6 등)도
  특정 흙에 맞춘 값이 아니다 (`docs/map_server.md` 5.5 "비교 기준은 실측값이 아니다").
- Godot 화면 글자는 영어와 숫자만 쓴다. 한글을 쓰면 대체 글꼴을 찾느라 화면이 거의 멈춘다 (위 Godot 절).
