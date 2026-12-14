# robotics-ai: Duckiebot·SO-101 협업 물류 시스템

Isaac Sim에서 Duckiebot이 라인을 따라 적재 구역에 도킹하면 SO-101이 큐브를 실어 주고(시뮬레이션 파트), 실물 SO-101은 ACT 모방학습으로 큐브를 상자에 넣는(실물 로봇 파트) 2026 Robotics & AI 기말 프로젝트입니다.

- 시연 영상(1분): [`media/demo_1min.mp4`](media/demo_1min.mp4) (59.5 s. B-1 → R4 → B-2 성공·실패 → Part A·통합 미션, 배속은 화면에 표시)
- 부분 영상: [`media/b1_pick_place_2x.mp4`](media/b1_pick_place_2x.mp4) (B-1, 2배속), [`media/b1_r4_leader_teleop.mp4`](media/b1_r4_leader_teleop.mp4) (R4), [`media/b2_T17_p5_success_phone.mp4`](media/b2_T17_p5_success_phone.mp4) (B-2)

## 1. 시스템 구성

| 구성 요소 | 역할 | 위치 |
|---|---|---|
| Duckiebot (Isaac Sim) | 카메라 영상처리로 검은 라인 추종, 빨간 정지선에서 도킹 정지, LED 상태 표시 | `part_a/` |
| SO-101 (Isaac Sim) | 경로점 + 3차 보간으로 큐브를 집어 적재함에 놓음, leader arm 원격조작 | `ros2_ws/src/so101_b1/`, `isaac/` |
| Mission manager | 도착 신호 → 적재 시작 → 적재 완료 → LED 순서 관리, 실패 처리 | `integration/` |
| SO-101 (실물) | 손목 카메라 1대 + ACT 정책으로 큐브를 상자에 넣음 | `real/b2/`, `results/b2/` |

```
[Isaac Sim]  Duckiebot ──/duckie/camera/image_raw──▶ line_follower ──/duckie/cmd_vel──▶ Duckiebot
                                                        │ /mission/arrived
                                                        ▼
             LED 서비스 ◀──/duckie/led/{green,blue,red}── mission_manager
                                                        │ /mission/load_start      ▲ /mission/loaded
                                                        ▼                          │
             SO-101 ◀──/so101/joint_command── cmd_mux ◀── waypoint_pnp ────────────┘
                                                 ▲
[실습실]     leader arm ── leader_teleop ────────┘ (/so101/cmd/teleop, R4)
```

| 환경 | 버전 |
|---|---|
| Part A, 통합 미션 | Isaac Sim 5.1.0, ROS 2 Humble, Windows 10 + WSL2 Ubuntu 22.04 |
| Part B-1 | Isaac Sim 4.5.0, ROS 2 Humble, Ubuntu 22.04 |
| Part B-2 | Jetson, LeRobot 0.4.2 (평가), Google Colab T4 (학습) |

## 2. 인터페이스 표

| 토픽·서비스 | 메시지 타입 | 발행자(서버) | 구독자(클라이언트) | 단위·의미 |
|---|---|---|---|---|
| `/duckie/cmd_vel` | geometry_msgs/Twist | line_follower | Isaac Sim (MotorGraph) | 고수준 제어. linear.x [m/s], angular.z [rad/s] (양수 = 왼쪽 회전) |
| `/duckie/wheel_cmd` | sensor_msgs/JointState | 사용자 | Isaac Sim (WheelGraph) | 저수준 제어. `left_wheel_hinge`, `right_wheel_hinge` 속도 [rad/s] |
| `/duckie/camera/image_raw` | sensor_msgs/Image | Isaac Sim | line_follower | 전방 카메라 RGB 480×240 |
| `/duckie/led/red`, `/green`, `/blue` | std_srvs/Trigger | Isaac Sim (LED 서비스) | mission_manager | LED 색 변경 |
| `/mission/arrived` | std_msgs/Bool | line_follower | mission_manager | True = 정지선에서 정지함 |
| `/mission/load_start` | std_msgs/Empty | mission_manager | waypoint_pnp | 경로점 적재 시작 |
| `/mission/loaded` | std_msgs/Bool | waypoint_pnp | mission_manager | True = 경로점 실행 완료, False = 중단 |
| `/so101/joint_states` | sensor_msgs/JointState | Isaac Sim | B-1 노드 | 관절 위치 [rad], 속도 [rad/s], 60 Hz |
| `/so101/joint_command` | sensor_msgs/JointState | cmd_mux | Isaac Sim | 관절 목표 위치 [rad] |
| `/so101/cmd/waypoint` | sensor_msgs/JointState | waypoint_pnp | cmd_mux | 경로점 보간 목표 [rad], 50 Hz |
| `/so101/cmd/teleop` | sensor_msgs/JointState | leader_teleop | cmd_mux | leader 변환 목표 [rad], 30 Hz |
| `/so101/set_mode` | std_srvs/SetBool | cmd_mux | 사용자 | true = 원격조작, false = 경로점 |
| `/so101/pick_place` | std_srvs/Trigger | waypoint_pnp | 사용자 | 경로점 적재 1회 시작 |
| `/clock` | rosgraph_msgs/Clock | Isaac Sim | 각 노드 | 시뮬레이션 시간 |

**중복 수신·재실행 방지**

- `line_follower`: 정지선을 연속 3프레임 검출한 첫 순간에만 `/mission/arrived`를 발행합니다(`docked` 플래그). 이후 노드를 다시 시작할 때까지 DOCKED 상태를 유지합니다.
- `mission_manager`: `WAIT_ARRIVAL` 상태에서만 도착 신호를, `LOADING` 상태에서만 적재 완료 신호를 처리합니다. 그 밖의 신호는 로그를 남기고 무시합니다.
- `waypoint_pnp`: IDLE이고 경로점 모드일 때만 시작 신호를 받습니다. 실행 중 같은 신호와, 끝난 뒤 2 s 안에 온 신호는 무시합니다.
- `cmd_mux`: 경로점 실행 중에는 모드 전환을 거부하고, 비활성 모드의 명령은 버립니다.
- 새 미션은 시뮬레이션을 초기화하고 노드를 다시 실행해 시작합니다.

## 3. 디렉터리 구조

```text
part_a/            Duckiebot 모델(assets), 장면(scenes), 주행·LED 스크립트(scripts), 시험 결과(results)
integration/       mission_manager_node.py, 통합 미션 실행 캡처(images)
isaac/             SO-101 Isaac Sim 실행 스크립트, 장면 USD
ros2_ws/src/so101_b1/   SO-101 ROS 2 패키지 (waypoint_pnp, cmd_mux, leader_teleop, trial_runner)
assets/so101/      SO-101 URDF·메시 (SO-ARM100)
tools/             FK/IK, 경로점 생성, leader 관절값 중계
real/b2/           실물 ACT 평가 스크립트 (LeRobot 실행 명령)
results/b1, b2/    시험 기록 (CSV, 관절 로그, 손실 곡선, 배치 사진)
docs/              part_b1.md, part_b2.md
media/             시연 영상
Integration_README.md   통합 미션 상세
```

## 4. Isaac Sim 장면 준비

| 장면 | USD 위치 | 여는 방법 |
|---|---|---|
| Duckiebot 직선 트랙 | `part_a/scenes/duckiebot_straight.usd` | Isaac Sim 5.1.0에서 File > Open, MotorGraph·CameraGraph 활성 확인 |
| Duckiebot 곡선 트랙 | `part_a/scenes/duckiebot_curve.usd` | 위와 같음 |
| SO-101 Pick-and-Place | `isaac/scenes/so101_b1_scene.usd` | `bash isaac/run_sim.sh` (스크립트가 장면을 만들고 엽니다) |
| 통합 미션 (Duckiebot + SO-101) | `part_a/scenes/integration_mission.usd` | Isaac Sim 5.1에서 File > Open. `isaac/scenes/so101_b1_scene.usd`를 상대 경로로 참조하므로 저장소 구조 그대로 열어야 합니다 ([`Integration_README.md`](Integration_README.md) 8.3) |

- Duckiebot 모델: `part_a/assets/duckiebot_description/` (Duckietown 모델 기반)
- SO-101 모델: `assets/so101/so101_new_calib.urdf` (SO-ARM100 공식 URDF, Apache-2.0)

## 5. Part A 실행

상세: [`part_a/README.md`](part_a/README.md)

```bash
# Isaac Sim (Windows CMD): C:\isaacsim\ros2_tools\run_isaac_ros2.bat → 장면 열기 → Play
# LED 서비스: Isaac Sim의 Window > Script Editor에서 part_a/scripts/duckie_led_service.py 실행
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
python3 part_a/scripts/line_follower.py          # 라인 추종·정지선 정지

# 개별 확인
ros2 service call /duckie/led/green std_srvs/srv/Trigger "{}"
ros2 topic pub --rate 10 /duckie/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.05}, angular: {z: 0.0}}"
ros2 topic pub --rate 10 /duckie/wheel_cmd sensor_msgs/msg/JointState "{name: ['left_wheel_hinge', 'right_wheel_hinge'], velocity: [3.0, 3.0]}"
```

고수준 제어는 MotorGraph만, 저수준 제어는 WheelGraph만 켠 상태에서 실행합니다.

## 6. Part B-1 실행

상세: [`docs/part_b1.md`](docs/part_b1.md) (관절 표, 경로점 표, 물리 설정 근거, 시험 기록, leader 변환식)

```bash
cd ros2_ws && source /opt/ros/humble/setup.bash && colcon build --symlink-install && cd ..
bash isaac/run_sim.sh                                   # 터미널 1 (ROS를 source하지 않은 셸)
source /opt/ros/humble/setup.bash && source ros2_ws/install/setup.bash
ros2 launch so101_b1 b1_sim.launch.py                   # 터미널 2: cmd_mux + 경로점 노드
ros2 service call /so101/pick_place std_srvs/srv/Trigger              # 경로점 Pick-and-Place 1회
ros2 service call /so101/set_mode std_srvs/srv/SetBool "{data: true}" # 원격조작 모드 (false = 경로점 모드)
ros2 launch so101_b1 b1_sim.launch.py teleop:=true port:=/dev/ttyACM0 leader_id:=my_leader  # leader arm 포함 (R4)
```

## 7. Part B-2

상세: [`docs/part_b2.md`](docs/part_b2.md), 전체 시도 기록 [`results/b2/b2_eval_log.md`](results/b2/b2_eval_log.md)

| 항목 | 내용 |
|---|---|
| 데이터셋 | https://huggingface.co/datasets/yeonkk/so101_cube_to_box (유효 30 에피소드, 위치 5곳 × 6개) |
| 모델 | https://huggingface.co/kwmin122/act_cube_to_box (ACT, 30,000 step) |
| 평가 기록 | https://huggingface.co/datasets/kwmin122/eval_b2_act_cube_to_box |
| 결과 | 2/15 (학습 위치 2/10, 새 위치 0/5). 12월 14일 케이블 재연결 뒤 추가 시험 3/9 (학습 위치 3/7, 새 위치 0/2, 본 평가와 합산하지 않음) |

- 학습: Google Colab T4에서 LeRobot `lerobot-train`으로 ACT를 학습했습니다(batch 8, 30,000 step, chunk_size 100, seed 1000, 5,000 step마다 checkpoint). 손실 기록은 `results/b2/train/`에 있습니다.
- 평가: Jetson에서 follower 팔과 손목 카메라(640×480, 25 fps)로 실행했습니다. `real/b2/run_main.sh`가 시작 자세를 확인한 뒤 `real/b2/eval3.sh`를 부릅니다.

```bash
# 평가 1회 (Jetson). 시도 이름은 기록 파일 이름에 쓰입니다
NSTEPS=100 TLIMIT=60 bash real/b2/eval3.sh <모델 폴더> <시도 이름>
```

`eval3.sh`는 `lerobot-record`와 같은 인자로 `real/b2/act_telemetry_record.py`를 실행해, 정책 실행과 함께 손목 카메라 프레임·명령·모터 전압·전류를 저장합니다.

## 8. 통합 미션 실행

상세: [`Integration_README.md`](Integration_README.md) (상태 전이, 실패 처리, 시험 결과)

Isaac Sim에서 통합 장면을 열고 Play한 뒤 터미널 3개를 순서대로 실행합니다.

```bash
# 터미널 1: mission manager
source /opt/ros/humble/setup.bash
python3 integration/mission_manager_node.py

# 터미널 2: SO-101 제어 노드
source /opt/ros/humble/setup.bash && source ros2_ws/install/setup.bash
ros2 launch so101_b1 b1_sim.launch.py

# 터미널 3: Duckiebot 라인 추종 (실행하면 미션이 시작됩니다)
source /opt/ros/humble/setup.bash
python3 part_a/scripts/line_follower.py
```

이후 사람의 명령 없이 주행 → 정지 → LED green → 적재 → LED blue로 진행합니다. 적재 실패 신호(`/mission/loaded=False`)를 받거나 120초 안에 완료 신호가 없으면 STOP 상태로 가고 LED가 red가 됩니다.

## 9. 시험 방법

| 시험 ID | 초기 조건 | 기대 동작 |
|---|---|---|
| T01~T10 (Part A 기능) | 장면 Play, 해당 그래프 활성 | 직진·회전·좌우 바퀴 개별 구동, 영상 수신, LED 세 색 전환, 라인 검출 |
| T11~T13 (Part A 주행) | 직선 트랙, 출발 위치 중앙 / Y +0.03 m / Y −0.03 m | 라인을 벗어나지 않고 주행, 정지선에서 정지 |
| T14 | 곡선 트랙 | 곡선 구간을 따라 주행, 정지선에서 정지 |
| T15, T16 | 정지선 앞 / 라인이 없는 곳 | 정지선 검출 시 정지 / 라인을 놓치면 전진하지 않고 정지 |
| B-01~B-10 | 팔 home 자세, 큐브 (0.200, 0.080) m, 적재함 중심 (0.040, −0.200) m | 경로점으로 큐브를 집어 적재함에 놓음. 그리퍼를 연 뒤 2 s에 큐브가 적재함 안에 있으면 성공 |
| I-01~I-03 | Duckiebot 지정 출발 위치·방향, SO-101 home 자세 | 출발부터 적재 완료(LED blue)까지 자동 진행 |
| F-01, F-02 (통합 실패 처리, 12/14) | LOADING 상태에서 `loaded=False` 발행 / 완료 신호 미발행 | STOP 전환과 LED red (시간 초과는 120초 뒤) |
| B-2 평가 1~15 | 큐브를 P1~P5(학습 위치) 또는 N1·N2(새 위치)에 놓음, 팔 시작 자세 | 60초 안에 큐브를 상자에 넣고 그리퍼가 떨어짐 |
| B-2 추가 시험 A1~A9 (12/14) | 모터 사이 케이블을 다시 꽂은 뒤 같은 조건 | 위와 같음. 본 평가와 합산하지 않음 |

```bash
# B-01~B-10 자동 실행 (시도 사이 자동 초기화, 결과 CSV + 관절 로그 저장)
ros2 run so101_b1 trial_runner --ros-args -p n_trials:=10 -p out_dir:=results/b1
```

결과: Part A [`part_a/results/test_results.md`](part_a/results/test_results.md), B-1 [`results/b1/b1_trials.csv`](results/b1/b1_trials.csv), 통합 [`Integration_README.md`](Integration_README.md), B-2 [`results/b2/b2_trials.csv`](results/b2/b2_trials.csv), B-2 추가 시험 [`results/b2/b2_trials_add_1214.csv`](results/b2/b2_trials_add_1214.csv)

## 10. 팀원 및 역할

| 팀원 (GitHub) | 역할 |
|---|---|
| ddoguma | Part A: Duckiebot 모델·장면, ROS 2 모터·LED·카메라, 라인 추종·정지선 정지 / 발표 |
| asdf73838527-cyber | 통합 미션: mission manager, Part A 연동 수정, 통합 시험 / 발표자료 |
| kwmin122 | Part B-1·R4: SO-101 시뮬레이션, 경로점 Pick-and-Place, leader arm 원격조작 / Part B-2: 데이터 수집, ACT 학습·실물 평가 (yeon-03와 공동) / 보고서 |
| yeon-03 | Part B-2: 데이터 수집, ACT 학습·실물 평가 (kwmin122와 공동) / 실물 라이브 시연 |

이름과 기여도(%)는 최종 보고서에 적습니다.
