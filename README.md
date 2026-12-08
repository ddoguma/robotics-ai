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
