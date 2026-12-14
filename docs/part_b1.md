# Part B-1: SO-101 시뮬레이션 (R3 경로점 Pick-and-Place, R4 leader arm 원격조작)

보고서 3절(Part B-1 · R4)과 5절(시험 기록표 B-xx)에 옮겨 쓸 자료입니다. 모든 수치는 이 저장소의 코드와
`results/b1/` 로그에서 나온 값입니다.

| 항목 | 내용 |
|---|---|
| 시뮬레이터 | Isaac Sim 4.5.0 (pip, conda env `env_isaaclab`, Python 3.10), PhysX 240 Hz |
| ROS 2 | Humble (노드: 시스템 `/opt/ros/humble`, Isaac 쪽: 내장 Humble 브리지 rclpy), `RMW_IMPLEMENTATION=rmw_fastrtps_cpp` |
| 로봇 모델 | TheRobotStudio SO-ARM100 `Simulation/SO101/so101_new_calib.urdf` (commit 141aea7, Apache-2.0, 수정 없음) |
| 실행 PC | Ubuntu 22.04, RTX 4060 Laptop GPU |

## 1. 구성

```
isaac/so101_b1_sim.py   장면 구성(URDF 임포트, 큐브, 적재함) + ROS 2 관절 인터페이스 (Isaac Sim 프로세스)
isaac/run_sim.sh        실행 스크립트 (Isaac 내장 ROS 2 라이브러리 경로 설정)
isaac/scenes/so101_b1_scene.usd   저장된 장면 (통합 미션 장면에 가져다 쓸 수 있음)
ros2_ws/src/so101_b1/   ROS 2 패키지
  waypoint_pnp.py       경로점 표를 3차 보간으로 재생 → /so101/cmd/waypoint
  leader_teleop.py      실물 leader arm(LeRobot) → /so101/cmd/teleop
  cmd_mux.py            모드 분리: 활성 모드의 명령만 /so101/joint_command 로 전달
  trial_runner.py       B-xx 반복 시험 자동 실행 + 관절 명령 로그 저장
  config/b1_scene.yaml  큐브·적재함 위치, 마찰, drive 게인
  config/waypoints.yaml 경로점 표 (tools/gen_waypoints.py 가 IK로 생성)
  config/leader_map.yaml leader → sim 부호·영점 보정값
tools/so101_kinematics.py  URDF 기반 순기구학·역기구학 (numpy)
tools/gen_waypoints.py     장면 좌표 → IK → 경로점 표
```

```
 leader arm ─USB─ leader_teleop ──/so101/cmd/teleop───┐
                                                       ├─ cmd_mux ─/so101/joint_command─▶ Isaac Sim SO-101
 mission manager ─/mission/load_start─▶ waypoint_pnp ─/so101/cmd/waypoint─┘                      │
                ◀────/mission/loaded─────────┘          ◀──────────────/so101/joint_states────────┘
```

## 2. 인터페이스 표

| 이름 | 타입 | 발행자 | 구독자 | 단위·의미 |
|---|---|---|---|---|
| `/so101/joint_states` | sensor_msgs/JointState | Isaac Sim | waypoint_pnp, cmd_mux, trial_runner | position [rad], velocity [rad/s], effort [N·m], 60 Hz |
| `/so101/joint_command` | sensor_msgs/JointState | cmd_mux | Isaac Sim | 관절 목표 위치 [rad], 이름으로 지정(일부 관절만 보내도 됨) |
| `/so101/cmd/waypoint` | sensor_msgs/JointState | waypoint_pnp | cmd_mux | 경로점 보간 목표 [rad], 50 Hz |
| `/so101/cmd/teleop` | sensor_msgs/JointState | leader_teleop | cmd_mux | leader 변환 목표 [rad], 30 Hz |
| `/so101/mode` | std_msgs/String (latched) | cmd_mux | waypoint_pnp | `waypoint` / `teleop` |
| `/so101/set_mode` | std_srvs/SetBool (srv) | 사용자·mission manager | cmd_mux | true=teleop, false=waypoint |
| `/so101/pick_place` | std_srvs/Trigger (srv) | 사용자·trial_runner | waypoint_pnp | 경로점 적재 1회 시작 |
| `/mission/load_start` | std_msgs/Empty | mission manager | waypoint_pnp | 적재 시작 명령 |
| `/mission/loaded` | std_msgs/Bool | waypoint_pnp | mission manager | True=경로점 실행 완료, False=중단 |
| `/so101/pnp_state` | std_msgs/String (latched) | waypoint_pnp | cmd_mux, trial_runner | 현재 경로점 이름 / `IDLE` |
| `/so101/sim/cube_pose` | geometry_msgs/PoseStamped | Isaac Sim | trial_runner | 큐브 ground truth [m], **평가·로그 전용** (제어에 쓰지 않음) |
| `/so101/sim/reset` | std_srvs/Trigger (srv) | trial_runner | Isaac Sim | 시도 사이에 팔 home·큐브 시작 위치로 복귀 |
| `/clock` | rosgraph_msgs/Clock | Isaac Sim | 모든 B-1 노드 (`use_sim_time:=true`) | 시뮬레이션 시간 120 Hz. 녹화로 시뮬레이션이 느려져도 보간 시간이 sim 시간을 따름 |

**중복·상태 불일치 신호 처리 방법** (README에 적어야 하는 항목):
- `waypoint_pnp`는 `IDLE` 상태이고 모드가 `waypoint`일 때만 시작 요청을 받습니다. 실행 중에 같은 신호가 다시 오면
  무시하고 로그에 `ignored (already running)`을 남깁니다. 직전 실행이 끝나고 2 s(`min_restart_interval`) 안에 온 요청도 무시합니다.
- 실행 중에 모드가 teleop으로 바뀌면 즉시 중단하고 `/mission/loaded=False`를 보냅니다.
- `cmd_mux`는 경로점 실행 중(`pnp_state != IDLE`)에는 모드 전환 요청을 거부합니다.

## 3. 관절 이름·순서·단위·제한 표 (R3)

| # | 관절 | 단위 | 하한 | 상한 | 0점 | drive (sim) |
|---|---|---|---|---|---|---|
| 1 | shoulder_pan | rad | −1.920 (−110.0°) | 1.920 (110.0°) | 범위 중앙 | force, kp 150 N·m/rad, kd 6, 최대 10 N·m |
| 2 | shoulder_lift | rad | −1.745 (−100.0°) | 1.745 (100.0°) | 범위 중앙 | 〃 |
| 3 | elbow_flex | rad | −1.690 (−96.8°) | 1.690 (96.8°) | 범위 중앙 | 〃 |
| 4 | wrist_flex | rad | −1.658 (−95.0°) | 1.658 (95.0°) | 범위 중앙 | 〃 |
| 5 | wrist_roll | rad | −2.744 (−157.2°) | 2.841 (162.8°) | 범위 중앙 | 〃 |
| 6 | gripper | rad | −0.175 (−10.0°) | 1.745 (100.0°) | 닫힘 부근 | force, kp 8, kd 0.4, 최대 2 N·m |

- 순서는 URDF·Isaac Sim articulation DOF 순서와 같습니다(임포트 후 `robot.dof_names`로 확인).
- `so101_new_calib`는 각 관절의 0점이 가동 범위 중앙이며, LeRobot 보정(`mid = (min+max)/2`)과 같은 규약입니다.
- FK 검증: 같은 관절각에서 Isaac Sim의 `gripper_frame_link` 위치와 `tools/so101_kinematics.py` FK 결과의 차이가
  2.7 mm(관절 0°, 팔을 수평으로 편 자세라 중력 처짐 포함), 1.0 mm(home)입니다(drive 수정 후 probe 결과).

## 4. 경로점 표와 보간 방식 (R3)

장면: SO-101 base = 원점, 큐브(25 mm, 20 g) 중심 (0.200, 0.080, 0.0125) m, 적재함(내부 90×90 mm, 바닥 높이 0.030 m,
벽 높이 25 mm) 중심 (0.040, −0.200) m. TCP = URDF `gripper_frame_link`.

| # | 경로점 | TCP 목표 [m] | pan | lift | elbow | w_flex | w_roll | gripper | 이동 [s] | 정지 [s] |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | home | - | 0.0 | −40.0 | 30.0 | 70.0 | 0.0 | 5.0 | 2.0 | 0.3 |
| 2 | open | - | 0.0 | −40.0 | 30.0 | 70.0 | 0.0 | 60.0 | 0.8 | 0.2 |
| 3 | pre_grasp | (0.187, 0.080, 0.060) | −27.3 | −8.8 | 16.5 | 82.4 | −23.5 | 60.0 | 2.0 | 0.3 |
| 4 | grasp | (0.187, 0.080, 0.010) | −27.3 | −1.9 | 30.9 | 61.1 | −23.5 | 60.0 | 1.5 | 0.5 |
| 5 | close | (0.187, 0.080, 0.010) | −27.3 | −1.9 | 30.9 | 61.1 | −23.5 | −10.0 | 1.0 | 0.8 |
| 6 | lift | (0.187, 0.080, 0.100) | −27.3 | −13.2 | 4.0 | 95.0 | −23.5 | −10.0 | 1.5 | 0.3 |
| 7 | above_bin | (0.046, −0.188, 0.100) | 88.8 | −4.0 | −5.9 | 95.0 | −23.5 | −10.0 | 2.5 | 0.3 |
| 8 | place | (0.046, −0.188, 0.052) | 88.9 | 1.5 | 8.0 | 80.5 | −23.5 | −10.0 | 1.5 | 0.5 |
| 9 | release | (0.046, −0.188, 0.052) | 88.9 | 1.5 | 8.0 | 80.5 | −23.5 | 60.0 | 0.8 | 0.8 |
| 10 | retreat | (0.046, −0.188, 0.100) | 88.8 | −4.0 | −5.9 | 95.0 | −23.5 | 60.0 | 1.2 | 0.2 |
| 11 | home_end | - | 0.0 | −40.0 | 30.0 | 70.0 | 0.0 | 5.0 | 2.0 | 0.0 |

※ 위 표와 B-01~B-10 시험(10/10)은 통합 장면 보정 전 값 기준입니다. 통합 미션에 맞춰 적재함 바닥 높이를 0.030 → 0.0307 m, place·release 높이를 0.052 → 0.0527 m (shoulder_lift 1.49 → 1.44°, elbow_flex 8.03 → 7.79°, wrist_flex 80.54 → 80.83°)로 바꿨고, 현재 `waypoints.yaml`·`b1_scene.yaml`은 보정 뒤 값입니다. 보정 뒤 값으로 B-01~B-10을 다시 재지는 않았습니다.

(관절값 단위: °. 노드가 rad로 바꿔 보냅니다. 표는 `python3 tools/gen_waypoints.py`의 출력과 같습니다.)

**경로점 설계 (역기구학)**: `tools/so101_kinematics.py`가 URDF의 joint origin(xyz, rpy)과 축으로 동차변환을 곱해 FK를
계산하고, 감쇠 최소제곱(DLS) IK로 [TCP 위치 3 + 공구축(z) 방향 3]의 잔차를 줄입니다(wrist_roll은 고정).
- 파지·놓기 자세는 공구축이 수직 아래를 향하게 합니다(오차 < 1°, 위치 오차 < 1 mm).
- 운반 자세(lift, above_bin, retreat)는 공구축 기울기를 허용합니다. 수직 자세로는 TCP 높이 약 0.08 m까지만
  도달할 수 있기 때문입니다(아래 5절).
- wrist_roll은 손가락이 닫히는 축(TCP x축)이 큐브 면과 평행하도록 정합니다(정렬 오차 1.0°).
- **손가락 오프셋**: TCP 원점은 고정 손가락 안쪽 면에 있고, 움직이는 손가락은 TCP −x 쪽에 있습니다. 따라서 큐브 중심이
  TCP에서 −x 방향으로 13.5 mm(큐브 절반 + 1 mm) 떨어지도록 TCP 목표를 옮깁니다. 표의 TCP 목표가 큐브 중심과
  다른 이유가 이것입니다.

**보간**: 연속한 두 경로점 사이를 관절 공간 3차 다항식으로 잇습니다(양 끝 속도 0).

  q(t) = q₀ + (q₁ − q₀)(3s² − 2s³),  s = t/T,  최대 속도 = 1.5·|q₁ − q₀|/T

각 구간의 T는 표의 이동 시간과 `1.5·max|Δq| / v_max`(v_max = 120°/s) 중 큰 값입니다. 정지 시간 동안은 목표를 유지합니다.
첫 구간은 현재 측정 관절값에서 시작하므로 어느 자세에서 시작해도 목표가 튀지 않습니다. 명령 주기는 50 Hz입니다.

## 5. 물리 설정과 그 근거 (E2 "관절 설정이 적절한가", FAQ Q7)

| 설정 | 임포트 기본값 | 바꾼 값 | 이유·근거 |
|---|---|---|---|
| 관절 drive 타입 | `acceleration` | `force` | 기본값으로는 홈 자세에서 15~25° 처지고 관절 토크가 약 0.1 N·m에 그쳤습니다. acceleration drive는 게인에 링크 관성을 곱하는데 SO-101 링크는 매우 가벼워서 토크가 거의 나오지 않습니다. 서보처럼 토크 제한이 있는 PD로 동작하도록 force로 바꿨고, 바꾼 뒤 정적 오차는 0.3° 이하입니다. |
| 팔 kp / kd / 최대 토크 | 625 / 0 / 10 (USD 값) | 150 N·m/rad / 6 / 10 N·m | kd/kp = 40 ms 시상수로 오버슈트 없이 추종하도록 정했습니다. 최대 토크는 STS3215 정지 토크(7.4 V에서 약 2.9 N·m)보다 크게 잡았습니다. 실물보다 강한 이유는 시뮬레이션 링크 질량·마찰 모델 차이로 생기는 처짐을 막기 위해서입니다. |
| 그리퍼 kp / 최대 토크 | 〃 | 8 / 2 N·m | 닫힘 목표를 −10°(접촉점보다 안쪽)로 주고 토크를 2 N·m로 제한해 일정한 힘으로 쥐게 했습니다. 게인이 너무 크면 큐브가 튕겨 나갑니다. |
| 손가락 충돌체 | 링크 단위 mesh-merge + 기본 convex decomposition | 메시별 convex decomposition(최대 64 hull, voxel 800k, shrink-wrap) | 고정 손가락은 모터 마운트와 한 메시라서 거친 근사로는 손가락 사이 빈 공간이 막힙니다. 그러면 손이 큐브 윗면에 얹혀 파지하지 못합니다(시험 run2에서 3/3 실패). importer가 만든 mesh-merge API를 지우고 원본(`/colliders/<link>`) 메시마다 분해를 적용했습니다. |
| 마찰 | 0.5/0.5 | 손가락 1.5/1.2, 큐브 1.2/1.0, combine = max | 20 g 큐브를 2 N·m 그리퍼 토크로 미끄러짐 없이 들기 위한 값입니다. |
| contact / rest offset | 기본 | 2 mm / 0 | 25 mm 큐브에 비해 기본 offset이 커서 손가락이 떠 보이는 것을 줄였습니다. |
| solver 반복 | 기본 | 위치 32 / 속도 4 | 파지 중 접촉 안정화를 위해 늘렸습니다. |

**도달 범위 → 통합 미션 설계 조건** (Part A 팀원 공유용, `tools/so101_kinematics.py`로 계산):
- 공구축이 수직 아래일 때 TCP 높이는 반경 0.15~0.25 m에서 약 0.08 m 이하만 도달할 수 있습니다. 놓기 TCP 높이는
  적재함 바닥 + 22 mm이므로 **적재함 바닥 높이는 SO-101 base 기준 약 0.05 m 이하**여야 합니다. 더 높으면 SO-101에
  받침대를 두어 base를 올려야 합니다.
- 적재함 내부 90 mm, 큐브 25 mm, 놓기 오차(시험 최대 5.0 mm)를 고려하면, 고정 경로점으로 적재가 되는 적재함 중심
  위치 허용 오차는 **x·y 각 ±27 mm**입니다(= (90 − 25)/2 − 5). Duckiebot 도킹 허용 범위의 근거로 쓸 수 있습니다.
  방향(yaw)은 적재함 벽과 큐브가 서로 간섭하지 않는 범위에서 영향이 작습니다(통합 장면에서 추가 확인 필요).

## 6. Leader arm 원격조작 (R4)

**변환식** (`leader_teleop.py`, `config/leader_map.yaml`):

1. LeRobot 보정(degrees 모드): `deg_i = (raw_i − mid_i) × 360 / 4096`, `mid_i = (range_min_i + range_max_i)/2`.
   raw는 STS3215 위치값(0~4095)이고, homing offset은 `lerobot-calibrate`가 모터에 기록합니다.
2. 시뮬레이션 관절각: `rad_i = sign_i × deg_i × π/180 + offset_i`. 두 모델 모두 0점이 범위 중앙이므로
   초기값은 sign = +1, offset = 0입니다.
3. 그리퍼: LeRobot 0 %(닫힘)~100 %(열림) → `rad = (−5° + 100° × pct/100) × π/180`.

**모드 분리**: `cmd_mux`가 두 입력 중 활성 모드의 명령만 `/so101/joint_command`로 내보내고 나머지는 버립니다.
- 모드 전환: `ros2 service call /so101/set_mode std_srvs/srv/SetBool "{data: true}"`(teleop) / `false`(waypoint)
- teleop으로 바뀌면 1.5 s 동안 현재 자세에서 leader 자세로 선형 혼합해 팔이 튀지 않게 합니다.
- waypoint로 바뀌면 현재 자세를 유지하고, 경로점 실행 중에는 전환을 거부합니다.

**실물 시험 결과 (12/11, 실습실)**:
- leader 보정: 실습실 젯슨에 있던 보정 파일(id `leader`, 12/10 보정)을 그대로 썼습니다.
- 관절을 하나씩 움직여 sim 관절이 같은 방향으로 따라 움직이는 것을 6개 관절 모두 눈으로 확인했습니다.
  `leader_map.yaml` 최종값은 초기값 그대로 **sign 전부 +1, offset 전부 0**입니다.
- 시연 영상: `media/b1_r4_leader_teleop.mp4` (실물 leader arm과 Isaac Sim 화면이 한 장면에 보임)

**연결 방식 (`backend:=udp`)**: Isaac Sim 노트북에 leader arm을 꽂을 USB 포트가 없어서, leader arm을 실습실 젯슨에
꽂고 관절값을 네트워크로 넘겼습니다. 변환식과 `cmd_mux`는 `backend:=lerobot`일 때와 같습니다.

```
leader arm ─USB─ 젯슨 (tools/leader_stream.py: SO101Leader.get_action(), 30 Hz, JSON 한 줄씩)
   ─ssh─ 중계 PC ─ssh(Tailscale)─ 노트북 (tools/udp_forward.py → UDP 127.0.0.1:9870)
   → leader_teleop (backend:=udp) → /so101/cmd/teleop → cmd_mux → Isaac Sim
```

## 7. 시험 결과

### 7.1 경로점 Pick-and-Place (R3) — `results/b1/b1_trials.csv`

성공 판정: `/mission/loaded=True`를 받고 그리퍼를 연 뒤 2 s가 지났을 때, 큐브 중심이 적재함 내부 영역 안에 있고 바닥에
안착(바닥 + 큐브 절반 ± 5 mm)해 있으면 성공입니다. 큐브 위치는 ground truth이며 평가에만 썼습니다.

| 시험 ID | 초기 조건 | 기대 동작 | 실제 결과 (큐브 최종 위치 [m], 적재함 중심 오차) | 성공 여부 | 실패 원인 |
|---|---|---|---|---|---|
| B-01 | 고정 초기 자세(home), 큐브 고정 위치 | 경로점으로 큐브를 적재함에 놓음 | (0.041, −0.197, 0.043), 3.4 mm | 성공 | - |
| B-02 | 〃 | 〃 | (0.042, −0.197, 0.043), 3.8 mm | 성공 | - |
| B-03 | 〃 | 〃 | (0.040, −0.196, 0.043), 3.6 mm | 성공 | - |
| B-04 | 〃 | 〃 | (0.040, −0.197, 0.043), 3.3 mm | 성공 | - |
| B-05 | 〃 | 〃 | (0.041, −0.196, 0.043), 3.9 mm | 성공 | - |
| B-06 | 〃 | 〃 | (0.040, −0.195, 0.043), 5.0 mm | 성공 | - |
| B-07 | 〃 | 〃 | (0.043, −0.197, 0.043), 3.8 mm | 성공 | - |
| B-08 | 〃 | 〃 | (0.042, −0.197, 0.043), 3.8 mm | 성공 | - |
| B-09 | 〃 | 〃 | (0.040, −0.196, 0.043), 4.4 mm | 성공 | - |
| B-10 | 〃 | 〃 | (0.041, −0.197, 0.043), 3.6 mm | 성공 | - |

**10/10 성공**, 1회 21.1 s, 적재함 중심 오차 평균 3.9 mm(최대 5.0 mm). 관절 명령·상태 로그(60 Hz)는
`results/b1/B-xx_joints.csv`에 있습니다.

노드를 sim 시간(`/clock`)으로 바꾼 뒤 다시 확인한 결과는 3/3 성공(오차 3.2~4.0 mm)입니다
(`results/b1/rerun_simtime/b1_trials.csv`).

최종 설정에 이르기까지의 실패 기록 (보고서 "실패 원인 분석"에 쓸 수 있음):

| 단계 | 결과 | 원인 | 조치 |
|---|---|---|---|
| run1 | 0/3, 파지 실패 | drive가 acceleration 타입이라 관절이 명령을 따라가지 못하고 처짐 | force drive로 변경 |
| run2 | 0/3, 파지 실패·밀어냄 | 손가락 충돌체가 mesh-merge 근사로 손가락 사이를 막아 손이 큐브 위에 얹힘 | 메시별 convex decomposition |
| run3 | 10/10 | - | - |

### 7.2 모드 분리·신호 처리 (R4, 통합 미션 대비)

| 시험 | 기대 | 결과 |
|---|---|---|
| teleop 모드에서 `/so101/pick_place` 호출 | 거부 | `success=False, 'mode is teleop, switch to waypoint first'` |
| waypoint 모드에서 teleop 노드가 계속 발행 | 버림 | mux 로그 `dropping teleop commands while mode=waypoint (x601)` |
| 실행 중 `/mission/load_start` 중복 발행 | 무시 | `ignored (already running)`, 적재는 1회만 실행 |
| 실행 중 teleop 전환 요청 | 거부 | `pick-and-place running (open); refused` |
| 완료 신호 | `/mission/loaded=True` 1회 | `data: true` 1회 수신 |

### 7.3 원격조작 지연 (sine 테스트 입력, 실물 leader 없이)

leader 대신 `backend:=sine`을 넣고 `/so101/cmd/teleop`과 `/so101/joint_states`의 shoulder_pan을 상호상관해 측정했습니다.
- mux 통과 지연 0 ms, 명령 → sim 관절 **58 ms**, 지연을 보정한 뒤 잔차 0.01°
- 실물 leader arm으로 잰 값은 7.4에 있습니다.

### 7.4 실물 leader arm 원격조작 (R4) — `results/b1/r4/r4_teleop_log.csv`

`/so101/cmd/teleop`(명령)과 `/so101/joint_states`(sim 관절)를 함께 기록했습니다. 아래는 leader arm을 움직인
516.5 s 구간(명령 15,495개, 30.0 Hz, 명령 사이 최대 간격 0.16 s)의 값이고, 지연은 두 신호의 오차가 최소가 되는
시간 이동량입니다. 기록 파일의 마지막 약 56 s는 팔을 내려놓은 뒤와 종료 과정이라 계산에서 뺐습니다.

| 관절 | 명령 범위 [°] | sim 범위 [°] | 명령 → sim 지연 | 지연 보정 후 RMS 오차 | 상관계수 |
|---|---|---|---|---|---|
| shoulder_pan | −32.3 ~ 82.0 | −32.3 ~ 81.5 | 45 ms | 1.10° | 0.993 |
| shoulder_lift | −106.2 ~ 67.7 | −100.0 ~ 50.0 | 35 ms | 8.14° | 0.997 |
| elbow_flex | −55.2 ~ 97.2 | −54.9 ~ 96.8 | 55 ms | 4.38° | 0.997 |
| wrist_flex | 26.4 ~ 102.8 | 26.7 ~ 95.1 | 45 ms | 3.44° | 0.908 |
| wrist_roll | −31.8 ~ 51.1 | −65.5 ~ 51.0 | 40 ms | 2.19° | 0.976 |
| gripper | −5.0 ~ 52.0 | −13.4 ~ 87.1 | 60 ms | 10.83° | 0.941 |

- 명령 → sim 관절 지연은 35~60 ms로, sine 입력으로 잰 58 ms(7.3)와 같은 수준입니다.
- 이 지연에는 젯슨 → 노트북 전송 시간이 들어 있지 않습니다. 두 장비의 시계가 맞지 않아 직접 재지 못했고,
  ping 왕복 시간은 중계 PC↔젯슨 평균 14 ms, 노트북↔중계 PC(Tailscale 중계 서버 경유) 평균 85 ms였습니다.
- shoulder_lift는 sim 관절 하한 −100°, wrist_flex는 상한 95°에서 멈춥니다. leader arm이 그보다 더 움직여서 생긴 차이입니다.
- 한계 밖이 아닌데도 sim이 명령을 따라가지 못한 구간이 있습니다(예: shoulder_lift 명령 약 53°에 sim 약 34°).
  팔을 앞으로 숙인 자세에서 sim 팔이 테이블이나 물체에 닿은 것으로 추정하며, 접촉 여부를 따로 확인하지는 않았습니다.
  wrist_roll·gripper의 sim 범위가 명령 범위보다 넓은 것도 같은 종류의 순간적인 이탈입니다.

## 8. 실행 방법

```bash
# 0) 빌드 (한 번)
cd ros2_ws && source /opt/ros/humble/setup.bash && colcon build --symlink-install

# 1) Isaac Sim 장면 (새 터미널, ROS를 source하지 않은 셸)
bash isaac/run_sim.sh             # GUI
bash isaac/run_sim.sh --headless  # 헤드리스

# 2) ROS 2 노드 (새 터미널)
source /opt/ros/humble/setup.bash && source ros2_ws/install/setup.bash
ros2 launch so101_b1 b1_sim.launch.py                                  # mux + 경로점
ros2 launch so101_b1 b1_sim.launch.py teleop:=true port:=/dev/ttyACM0 leader_id:=my_leader   # + leader arm
ros2 launch so101_b1 b1_sim.launch.py teleop:=true backend:=sine       # leader 없이 시험
ros2 launch so101_b1 b1_sim.launch.py teleop:=true backend:=udp        # leader arm이 다른 PC에 꽂혀 있을 때 (UDP 9870)
#   leader arm 쪽 PC: python tools/leader_stream.py /dev/ttyACM0 <leader_id> 30 | ssh <노트북> python3 tools/udp_forward.py

# 3) 동작
ros2 service call /so101/pick_place std_srvs/srv/Trigger               # 경로점 적재 1회
ros2 topic pub --once /mission/load_start std_msgs/msg/Empty "{}"      # mission manager 방식
ros2 service call /so101/set_mode std_srvs/srv/SetBool "{data: true}"  # 원격조작 모드
ros2 service call /so101/set_mode std_srvs/srv/SetBool "{data: false}" # 경로점 모드
ros2 topic pub --once /so101/joint_command sensor_msgs/msg/JointState "{name: [shoulder_pan], position: [0.5]}"  # 관절 직접 명령(R3 확인)

# 4) 반복 시험 (시험 기록표 + 관절 로그)
ros2 run so101_b1 trial_runner --ros-args -p n_trials:=3 -p out_dir:=results/b1

# 장면·레이아웃을 바꿨으면 경로점 재생성
python3 tools/gen_waypoints.py
```

## 9. 시연 영상 (제출물: 1분 시연 영상의 B-1 부분)

| 파일 | 길이 | 내용 |
|---|---|---|
| `media/b1_pick_place_1x.mp4` | 26 s | home → 열기 → 접근 → 파지 → 들어올리기 → 운반 → 놓기 → 복귀, 1배속 |
| `media/b1_pick_place_2x.mp4` | 13 s | 같은 장면 2배속, 화면에 "2배속" 표시 (팀 1분 영상에 넣을 용도) |
| `media/b1_r4_leader_teleop.mp4` | 20 s | R4 증빙: 실물 leader arm을 움직이면 Isaac Sim 속 팔이 따라 움직임 (휴대폰 촬영, 1080p, 소리 없음) |

- Isaac Sim 헤드리스 렌더링(Replicator 카메라, 1280×720, sim 시간 30 fps)으로 녹화했습니다. 다시 녹화하려면
  `bash isaac/run_sim.sh --headless --record media/b1_raw.mp4 --duration 30`을 실행하고 노드와 `/so101/pick_place`를 실행합니다.

## 10. 강좌 내용 매핑표 (B-1 해당 행, 보고서 6절)

| 강좌 주제 | 적용 위치 | 적용 이유 |
|---|---|---|
| ROS 입문 (토픽·서비스) | `/so101/joint_command`·`joint_states` 토픽, `/so101/pick_place`·`/so101/set_mode` 서비스, `/mission/*` 신호 | 시뮬레이터와 제어 노드, mission manager를 느슨하게 연결 |
| 좌표 변환 · D-H 표현 | `tools/so101_kinematics.py`: URDF joint origin(xyz·rpy)을 동차변환으로 연결 | SO-101 링크 좌표계·관절 축을 확인하고 FK를 Isaac Sim과 대조 (오차 ≤ 2.7 mm) |
| 순기구학 · 역기구학 | `tools/gen_waypoints.py`: 큐브·적재함 좌표 → DLS IK → 경로점 관절각, 도달 범위 계산 | 고정 큐브 위치에 맞는 파지 자세 산출, 짐칸 높이 한계·도킹 허용 범위 근거 |
| 궤적 계획 | `waypoint_pnp.py`: 3차 다항식 보간(끝 속도 0), 관절 속도 제한 120°/s | 경로점 사이를 부드럽게 이어 큐브가 흔들리거나 떨어지지 않게 함 |
| 센서 · 액추에이터 | `leader_teleop.py`: 서보 값(0~4095) → 각도 변환식, drive를 토크 제한 PD(force)로 모델링 | 실물 STS3215 서보와 같은 방식으로 시뮬레이션 관절 구동 |
| LeRobot SO-101 실습 | leader arm 보정(`lerobot-calibrate`), `SO101Leader.get_action()` | leader 관절값을 보정된 각도로 읽어 시뮬레이션에 반영 (R4) |
| Isaac Sim 입문 | URDF 임포트, 물리 재질·충돌 근사·drive 설정, ROS 2 Bridge, Replicator 녹화 | 장면 구성과 물리 설정, 시연 영상 |

## 11. 발표자료 초안 (B-1 담당 부분)

**슬라이드 2 (Part A · Part B-1 핵심 동작, R4) 중 B-1 절반**
- 그림: 영상 캡처 3장(파지 → 운반 → 적재) + 오른쪽에 짧은 경로점 표(pre_grasp, grasp, close, lift, place, release)
- 문구: "IK로 설계한 11개 경로점 + 3차 보간 → **10/10 적재 성공** (적재함 중심 오차 평균 3.9 mm)"
- 문구: "leader arm → 보정 각도 변환 → mux(모드 분리) → Isaac Sim, 명령 → sim 지연 35~60 ms" (그림: `media/b1_r4_leader_teleop.mp4` 캡처)

**슬라이드 4 (통합 미션과 실패·개선 분석) 중 B-1 항목**
- 실패 1: 관절이 처져 파지 실패 → importer drive가 acceleration 타입 → force로 변경
- 실패 2: 손이 큐브 위에 얹힘 → 손가락 충돌 근사가 틈을 막음 → 메시별 convex decomposition + 손가락 오프셋 13.5 mm

**슬라이드 5 (역할·기여도와 AI 활용·검증) 중 B-1 한 줄**
- "Claude Code로 Isaac Sim 스크립트·IK 초안 작성 → 관절 추종 시험으로 drive 설정 오류 발견·수정, 시험 로그로 파지 실패 원인 분석·수정"

## 12. 역할·기여도 문구 (보고서·발표자료 공통)

> Isaac Sim SO-101 임포트·관절 drive·충돌 설정(`isaac/so101_b1_sim.py`), FK/IK 기반 경로점 설계(`tools/gen_waypoints.py`),
> 경로점 Pick-and-Place 노드(`waypoint_pnp.py`), leader arm 원격조작·모드 분리 노드(`leader_teleop.py`, `cmd_mux.py`),
> B-01~B-10 시험·관절 로그, B-1 시연 영상

기여도(%)는 팀 합의로 정하고 보고서와 발표자료에 같은 값을 적습니다(다르면 −10점).

## 13. 고찰 재료: 경로점 방식의 적용 조건과 한계 (보고서 6절, ACT와 비교할 때)

- **적용 조건**: 큐브 위치와 적재함(Duckiebot 짐칸) 위치가 미리 정해져 있을 때만 동작합니다. 같은 조건에서는 10/10으로 매우 반복적입니다.
- **한계**: 큐브가 다른 곳에 있거나 Duckiebot이 허용 범위(±27 mm)를 벗어나 서면 실패합니다. 센서 피드백이 없어서
  파지 실패를 스스로 알지도 못합니다. `/mission/loaded`는 "실행이 끝났다"는 뜻일 뿐 적재 성공을 뜻하지 않습니다.
- **ACT와 대비**: ACT는 카메라로 큐브 위치를 보고 행동하므로 위치 변화에 대응할 여지가 있습니다. 대신 데이터와 학습이
  필요하고, 새 위치에서 성공률이 떨어지는지는 Part B-2 결과로 비교합니다.
- **개선안**: 그리퍼 관절 각도로 파지 성공을 판정해 실패하면 다시 시도하기, 큐브 위치를 바꾼 시험(일반화) 추가.

## 14. AI 도구 활용 내역 (B1 가점용 초안: 팀이 직접 검증한 내용만 남길 것)

| 단계 | 사용 도구 | 활용 방식 | 검증·수정 내용 |
|---|---|---|---|
| SO-101 임포트·관절 제어 | Claude Code | Isaac Sim 4.5 URDF 임포트·ROS 2 브리지 스크립트 초안 | probe 모드로 관절 추종을 시험했더니 홈 자세에서 15~25° 오차가 났습니다. USD drive 속성을 덤프해 importer 기본값이 `acceleration` drive임을 찾았고, `force`로 바꾼 뒤 오차가 0.3° 이하가 되었습니다. |
| 파지 | Claude Code | 경로점 생성(IK)·마찰 설정 초안 | 첫 경로점은 큐브 중심에 TCP를 맞췄습니다. 시험(run2) 관절 로그에서 하강 중 shoulder_lift가 −11.6°에서 막히는 것을 확인했습니다. 메시 단면을 분석해 TCP가 고정 손가락 면에 있음을 찾아 손가락 오프셋 13.5 mm를 넣었고, mesh-merge 충돌체도 메시별 분해로 바꿨습니다. 결과 10/10 성공. |
| 경로점 도달성 | Claude Code | IK 도구 작성 | 운반 높이 0.14 m에서 IK가 실패해 도달 범위를 계산했습니다(수직 자세 TCP ≤ 0.08 m). 적재함 높이를 낮추고 운반 구간에만 기울기를 허용하도록 수정했습니다. |
| 시연 영상 녹화 | Claude Code | 헤드리스 녹화·sim 시간(`/clock`) 전환 | 녹화 중 Isaac Sim을 다시 켜면 sim 시계가 0으로 돌아가 `waypoint_pnp`가 시작 요청을 "too soon"으로 거부하는 버그를 발견했습니다. 시계가 거꾸로 가면 이전 실행 기록을 지우도록 고친 뒤 3회 재시험해 3/3 성공을 확인했습니다. |
| 원격조작 지연 측정 | Claude Code | 상호상관 측정 스크립트 | 첫 측정값 285 ms가 비정상적이라 토픽 주기를 확인했습니다. 이전 시험에서 남은 teleop 노드 3개가 동시에 발행(90 Hz)하고 있었고, 정리 후 다시 측정해 58 ms를 얻었습니다. |

> 프롬프트 예시: "Isaac Sim 4.5.0으로 SO-101 URDF를 임포트하고 ROS 2 JointState로 관절을 제어하는 스크립트를 만들어 줘."
> 위 수치는 모두 이 저장소의 로그로 재현할 수 있으니, 보고서에 쓰기 전에 팀이 직접 한 번 더 실행해 확인하세요.

## 15. 참고문헌

- [1] TheRobotStudio, "SO-ARM100," GitHub repository. https://github.com/TheRobotStudio/SO-ARM100 (접속일: 2026-12-08)
- [2] NVIDIA, "Isaac Sim Documentation." https://docs.isaacsim.omniverse.nvidia.com/ (접속일: 2026-12-08)
- [3] Hugging Face, "LeRobot," GitHub repository. https://github.com/huggingface/lerobot (접속일: 2026-12-08)
