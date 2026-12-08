# robotics-ai
> 팀 README는 안내문 7.2절 구성으로 정리 예정입니다. 아래는 Part B-1 담당분입니다.

## 6. Part B-1: SO-101 시뮬레이션 실행

Isaac Sim 4.5.0 (conda `env_isaaclab`) + ROS 2 Humble. 상세 내용(인터페이스 표, 관절 표, 경로점 표, 물리 설정 근거,
시험 기록 B-01~B-10, leader 변환식)은 [docs/part_b1.md](docs/part_b1.md)에 있습니다.

```bash
cd ros2_ws && source /opt/ros/humble/setup.bash && colcon build --symlink-install && cd ..
bash isaac/run_sim.sh                                   # 터미널 1 (ROS를 source하지 않은 셸)
source /opt/ros/humble/setup.bash && source ros2_ws/install/setup.bash
ros2 launch so101_b1 b1_sim.launch.py                   # 터미널 2: mux + 경로점 노드
ros2 service call /so101/pick_place std_srvs/srv/Trigger              # 경로점 Pick-and-Place 1회
ros2 service call /so101/set_mode std_srvs/srv/SetBool "{data: true}" # 원격조작 모드 (false = 경로점 모드)
ros2 launch so101_b1 b1_sim.launch.py teleop:=true port:=/dev/ttyACM0 leader_id:=my_leader  # leader arm 포함
```

- 장면 USD: `isaac/scenes/so101_b1_scene.usd`, 모델: `assets/so101/` (SO-ARM100 공식 URDF, Apache-2.0)
- 통합 미션 연동: `/mission/load_start` (std_msgs/Empty) 수신 → 경로점 적재 → `/mission/loaded` (std_msgs/Bool) 발행
- 시연 영상: `media/b1_pick_place_1x.mp4`(26 s), `media/b1_pick_place_2x.mp4`(13 s, 2배속 표시)

### B-1 인터페이스 표

| 토픽·서비스 | 메시지 타입 | 발행자 | 구독자 | 단위·의미 |
|---|---|---|---|---|
| `/so101/joint_states` | sensor_msgs/JointState | Isaac Sim | B-1 노드 | 관절 위치 [rad], 속도 [rad/s], 토크 [N·m], 60 Hz |
| `/so101/joint_command` | sensor_msgs/JointState | cmd_mux | Isaac Sim | 관절 목표 위치 [rad] (이름 지정) |
| `/so101/cmd/waypoint` | sensor_msgs/JointState | waypoint_pnp | cmd_mux | 경로점 보간 목표 [rad], 50 Hz |
| `/so101/cmd/teleop` | sensor_msgs/JointState | leader_teleop | cmd_mux | leader 변환 목표 [rad], 30 Hz |
| `/so101/set_mode` | std_srvs/SetBool | 사용자 | cmd_mux | true = 원격조작, false = 경로점 |
| `/so101/mode` | std_msgs/String | cmd_mux | waypoint_pnp | 현재 모드 (latched) |
| `/so101/pick_place` | std_srvs/Trigger | 사용자 | waypoint_pnp | 경로점 적재 1회 시작 |
| `/mission/load_start` | std_msgs/Empty | mission manager | waypoint_pnp | 적재 시작 명령 |
| `/mission/loaded` | std_msgs/Bool | waypoint_pnp | mission manager | True = 경로점 실행 완료, False = 중단 |
| `/so101/sim/cube_pose` | geometry_msgs/PoseStamped | Isaac Sim | trial_runner | 큐브 ground truth [m], 평가 전용 |
| `/so101/sim/reset` | std_srvs/Trigger | trial_runner | Isaac Sim | 시도 사이 초기화 |
| `/clock` | rosgraph_msgs/Clock | Isaac Sim | B-1 노드 | sim 시간 (`use_sim_time:=true`) |

**중복·재실행 방지**: `waypoint_pnp`는 IDLE 상태이고 waypoint 모드일 때만 시작 신호를 받습니다. 실행 중에 같은 신호가
다시 오면 무시하고, 끝난 뒤 2 s 안에 온 신호도 무시합니다. 실행 중 모드가 바뀌면 중단하고 `/mission/loaded=False`를
보냅니다. `cmd_mux`는 경로점 실행 중에는 모드 전환을 거부하고, 비활성 모드에서 온 명령은 버립니다.

### B-1 시험 방법

| 시험 ID | 초기 조건 | 기대 동작 | 성공 판정 |
|---|---|---|---|
| B-01 ~ B-10 | 팔 home 자세, 큐브 (0.200, 0.080) m 고정, 적재함 중심 (0.040, −0.200) m | 경로점으로 큐브를 집어 적재함에 놓음 | 그리퍼를 연 뒤 2 s가 지났을 때 큐브 중심이 적재함 내부에 있고 바닥에 안착 |

```bash
# Isaac Sim + 노드를 띄운 상태에서 (시도 사이 자동 초기화, 결과 CSV + 관절 로그 저장)
ros2 run so101_b1 trial_runner --ros-args -p n_trials:=3 -p out_dir:=results/b1
```
