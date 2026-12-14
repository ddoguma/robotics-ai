
# robotics-ai

## 8. 통합 미션 실행

### 8.1 통합 미션 개요

본 통합 미션은 Isaac Sim 5.1 및 ROS 2 Humble 환경에서 Duckiebot과 SO-101을 연동하여 자율주행 및 자동 적재를 수행하는 시스템이다.

통합 미션은 다음과 같은 순서로 진행된다.

1. Duckiebot이 카메라 영상처리를 통해 검은 라인을 검출한다.
2. 검은 라인을 따라 주행하고 빨간 정지선을 검출하면 정지한다.
3. Mission Manager가 도착 신호를 수신하고 LED를 green으로 변경한다.
4. SO-101에 적재 시작 신호를 전달한다.
5. SO-101이 사전에 설정된 경로점을 따라 큐브를 Duckiebot의 적재함에 옮긴다.
6. 적재 완료 신호를 수신하면 LED를 blue로 변경하고 미션을 종료한다.

### 8.2 개발 및 실행 환경

- Simulator: Isaac Sim 5.1
- Middleware: ROS 2 Humble
- Language: Python 3
- Mobile Robot: Duckiebot
- Manipulator: SO-101
- Host OS: Windows 11
- Operating Environment: Ubuntu 22.04 (WSL2)
- ROS_DOMAIN_ID: 0
- RMW_IMPLEMENTATION: rmw_fastrtps_cpp

#### 주요 실행 파일

| 파일 | 역할 |
|---|---|
| `part_a/scenes/integration_mission.usd` | 최종 통합 미션 장면 |
| `integration/mission_manager_node.py` | 통합 미션 상태 및 실행 순서 관리 |
| `integration/so101_integration_bridge.py` | Isaac Sim과 ROS 2 간 SO-101 연동 |
| `part_a/scripts/line_follower.py` | Duckiebot 라인 추종 및 도착 신호 발행 |
| `ros2_ws/src/so101_b1/config/b1_scene.yaml` | SO-101 및 적재 환경 설정 |
| `ros2_ws/src/so101_b1/config/waypoints.yaml` | SO-101 적재 경로점 설정 |

### 8.3 실행 순서

#### 1. Isaac Sim 환경 준비

Isaac Sim 5.1에서 ROS 2 Bridge가 활성화되어 있는지 확인한다.

최종 통합 미션 장면을 연다.

```text
part_a/scenes/integration_mission.usd
```

통합 장면은 다음 SO-101 장면 파일을 상대 경로로 참조한다.

```text
../../isaac/scenes/so101_b1_scene.usd
```

따라서 Part A, Part B-1 및 통합 미션 변경 사항이 반영된 저장소 환경에서 실행해야 한다.

Duckiebot과 SO-101의 초기 위치 및 큐브 배치 상태를 확인한다.

#### 2. Duckiebot LED 서비스 실행

Isaac Sim의 Window → Script Editor를 열고 Duckiebot LED 서비스 스크립트를 실행한다.

```python
exec(open(
    r"C:\Users\user\Desktop\robotics-ai\part_a\scripts\duckie_led_service.py",
    encoding="utf-8"
).read())
```

위 경로는 실제 시연 환경의 경로이며, 다른 PC에서는 해당 파일의 실제 위치에 맞게 변경한다.

다음 메시지를 통해 LED 서비스 준비 여부를 확인한다.

```text
Duckiebot LED Service Ready!
```

#### 3. SO-101 Integration Bridge 실행

Isaac Sim의 Script Editor에서 다음 코드를 실행한다.

```python
exec(open(
    r"C:\Users\user\Downloads\robotics-ai-git\integration\so101_integration_bridge.py",
    encoding="utf-8"
).read())
```

파일 경로는 사용자의 저장소 위치에 맞게 변경한다.

SO-101 Integration Bridge는 Isaac Sim 내부의 관절 상태 및 큐브 위치를 ROS 2로 전달하고, ROS 2에서 수신한 관절 명령을 시뮬레이션에 적용한다.

다음 메시지를 통해 Bridge 준비 여부를 확인한다.

```text
SO101 Bridge Ready!
```

Isaac Sim에서 Play를 누르고 SO-101 초기화 여부를 확인한다.

```text
SO101 Initialized with HOME and gains!
```

#### 4. ROS 2 환경 설정

각 WSL 터미널에서 다음 환경 설정을 수행한다.

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
```

#### Terminal 1: Mission Manager 실행

통합 미션 프로젝트의 최상위 폴더에서 실행한다.

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

python3 integration/mission_manager_node.py
```

초기 상태를 확인한다.

```text
[INIT] 상태: WAIT_ARRIVAL
```

#### Terminal 2: SO-101 제어 노드 실행

Part B-1 패키지가 포함된 프로젝트의 최상위 폴더에서 실행한다.

최초 실행 시 ROS 2 패키지를 빌드한다.

```bash
source /opt/ros/humble/setup.bash
cd ros2_ws
colcon build --symlink-install
cd ..
```

이후 SO-101 제어 노드를 실행한다.

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

source ros2_ws/install/setup.bash
ros2 launch so101_b1 b1_sim.launch.py
```

통합 미션에서는 별도의 Isaac Sim 장면을 실행하지 않고 기존 통합 장면과 SO-101 Integration Bridge를 사용한다.

#### Terminal 3: Duckiebot 라인 추종 노드 실행

통합 미션 프로젝트의 최상위 폴더에서 실행한다.

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

cd part_a/scripts
python3 line_follower.py
```

Mission Manager와 SO-101 제어 노드가 준비된 상태에서 Duckiebot 주행을 시작한다.

빨간 정지선 검출, LED green 변경, 큐브 적재 및 LED blue 변경 여부를 확인한다.

#### ROS 2 통신 상태 확인

필요한 경우 다음 명령어를 통해 ROS 2 통신 상태를 확인한다.

```bash
ros2 topic list
ros2 service list
```

SO-101 관절 상태 확인:

```bash
ros2 topic echo /so101/joint_states --once
```

LED 서비스 동작 확인:

```bash
ros2 service call /duckie/led/green std_srvs/srv/Trigger {}
```

LED 서비스 단독 시험 후에는 미션 초기 상태로 복원한다.

※ 위 실행 절차는 최종 시연 환경을 기준으로 정리하였다. 업로드용 USD의 상대 경로 변경 후 외부 의존성 검사를 수행하였으며, 다른 PC에서의 전체 재실행 검증은 추가로 필요하다.

### 8.4 Mission Manager 상태 전이

Mission Manager는 다음 네 가지 상태를 기반으로 통합 미션을 관리한다.

| 상태 | 설명 |
|---|---|
| WAIT_ARRIVAL | Duckiebot 도착 신호 대기 |
| LOADING | SO-101 적재 명령 전달 및 완료 신호 대기 |
| DONE | 적재 완료 및 LED blue 변경 |
| STOP | 적재 실패 또는 시간 초과 처리 |

```mermaid
stateDiagram-v2
    [*] --> WAIT_ARRIVAL
    WAIT_ARRIVAL --> LOADING: arrived=True
    LOADING --> DONE: loaded=True
    LOADING --> STOP: loaded=False
    LOADING --> STOP: Timeout 120s
    DONE --> [*]
    STOP --> [*]
```

- WAIT_ARRIVAL: 도착 신호 대기
- LOADING: LED green 및 적재 시작 명령 전달
- DONE: LED blue 변경
- STOP: LED red 변경

### 8.5 ROS 2 통신 인터페이스

#### Topic

| Topic | Message Type | Publisher | Subscriber | 기능 |
|---|---|---|---|---|
| /mission/arrived | std_msgs/Bool | Duckiebot | Mission Manager | 도착 알림 |
| /mission/load_start | std_msgs/Empty | Mission Manager | SO-101 | 적재 시작 |
| /mission/loaded | std_msgs/Bool | SO-101 | Mission Manager | 적재 결과 전달 |
| /duckie/camera/image_raw | sensor_msgs/Image | Isaac Sim | Line Follower | 카메라 영상 전달 |
| /duckie/cmd_vel | geometry_msgs/Twist | Line Follower | Isaac Sim | Duckiebot 주행 제어 |
| /so101/joint_states | sensor_msgs/JointState | SO-101 Bridge | SO-101 제어 노드 | 관절 상태 전달 |
| /so101/joint_command | sensor_msgs/JointState | SO-101 제어 노드 | SO-101 Bridge | 관절 명령 전달 |
| /so101/sim/cube_pose | geometry_msgs/PoseStamped | SO-101 Bridge | ROS 2 모니터링 노드 | 큐브 위치 및 자세 전달 |

#### Service

| Service | Type | 기능 |
|---|---|---|
| /duckie/led/green | std_srvs/Trigger | 도착 및 적재 단계 표시 |
| /duckie/led/blue | std_srvs/Trigger | 미션 완료 표시 |
| /duckie/led/red | std_srvs/Trigger | 오류 상태 표시 |

### 8.6 신호 중복 및 오류 처리

Mission Manager는 현재 상태에 따라 미션 신호를 처리한다.

- WAIT_ARRIVAL 상태에서만 도착 신호를 처리한다.
- LOADING 상태에서만 적재 완료 신호를 처리한다.
- 중복 신호 및 현재 상태와 일치하지 않는 신호는 무시한다.
- 적재 실패 신호를 수신하면 STOP 상태로 전환한다.
- 적재 시작 후 120초 이내에 완료 신호를 수신하지 못하면 STOP 상태로 전환한다.
- 실패 시 LED를 red로 변경한다.

새로운 미션을 실행할 때는 시뮬레이션 환경을 초기화하고 관련 노드를 재실행한다.

#### 적재 실패 처리 시험

Mission Manager를 WAIT_ARRIVAL 상태에서 실행한 후 도착 신호를 발행한다.

```bash
ros2 topic pub --once /mission/arrived std_msgs/msg/Bool "{data: true}"
```

LOADING 상태로 전환된 것을 확인한 후 적재 실패 신호를 발행한다.

```bash
ros2 topic pub --once /mission/loaded std_msgs/msg/Bool "{data: false}"
```

적재 실패 신호 수신 후 STOP 상태로 전환되며 LED가 red로 변경되는 것을 확인하였다.

#### Timeout 처리 시험

Mission Manager를 초기화한 후 도착 신호를 발행한다.

```bash
ros2 topic pub --once /mission/arrived std_msgs/msg/Bool "{data: true}"
```

적재 완료 신호를 발행하지 않고 대기한다.

약 120.03초 후 Timeout이 발생하여 STOP 상태로 전환되고 LED가 red로 변경되는 것을 확인하였다.

두 시험은 실제 적재 제어 노드가 완료 신호를 발행하지 않는 조건에서 ROS 2 토픽을 이용하여 수행하였다.

### 8.7 통합 과정에서의 수정 사항

#### Mission Manager

- 상태 기반 미션 제어 구현
- Duckiebot 도착 신호 수신
- SO-101 적재 시작 신호 발행
- 적재 완료 신호 수신
- LED 상태 변경
- 중복 신호 및 적재 실패 처리
- 120초 적재 타임아웃 처리

구현 파일: `integration/mission_manager_node.py`

구현 브랜치: `feat/integration-mission`

#### Duckiebot 주행 및 통합 미션 연동 수정

통합 미션 수행을 위해 Part A의 라인 추종 노드를 수정하였다.

| 수정 항목 | 수정 내용 |
|---|---|
| 주행 속도 | base_speed 0.05에서 0.15로 변경 |
| 메시지 타입 | std_msgs/Bool 추가 |
| Publisher | /mission/arrived 토픽 추가 |
| 도착 신호 | 빨간 정지선 검출 조건 충족 시 True 발행 |
| 도킹 상태 | 도킹 상태 설정 위치 변경 |
| 중복 방지 | 최초 도킹 감지 시에만 도착 신호 발행 |

**1. 주행 속도 조정**

기존 주행 속도를 조정하여 통합 미션을 수행하였다.

수정 전:

```python
self.base_speed = 0.05
```

수정 후:

```python
self.base_speed = 0.15
```

**2. 도착 신호 Publisher 추가**

Mission Manager에 Duckiebot의 도착 정보를 전달하기 위해 Bool 메시지 타입과 Publisher를 추가하였다.

```python
from std_msgs.msg import Bool
```

```python
self.arrived_pub = self.create_publisher(
    Bool, '/mission/arrived', 10
)
```

**3. 빨간 정지선 검출 및 도착 신호 발행**

빨간 정지선 검출 횟수가 기준에 도달하고 아직 도킹하지 않은 경우, 도킹 상태를 설정하고 도착 신호를 발행하도록 수정하였다.

```python
if self.red_count >= 3:
    if not self.docked:
        self.docked = True
        self.get_logger().info(
            'RED STOP LINE DETECTED'
        )
        arrived_msg = Bool()
        arrived_msg.data = True
        self.arrived_pub.publish(arrived_msg)
```

도킹 상태를 먼저 설정하여 동일한 도착 신호가 반복적으로 발행되지 않도록 하였다.

이를 통해 Duckiebot의 도착 정보를 Mission Manager에 전달하고 SO-101의 자동 적재 동작과 연동하였다.

수정 파일: `part_a/scripts/line_follower.py`

수정 브랜치: `fix/part-a-integration`

Part A 수정 사항은 기존 팀원 코드와 구분하기 위해 별도의 브랜치에서 관리하였다.

#### SO-101 Integration Bridge 구현

Duckiebot과 SO-101을 하나의 Isaac Sim 장면에서 연동하기 위해 SO-101 Integration Bridge를 구성하였다.

주요 기능은 다음과 같다.

- SO-101 관절 명령 수신 및 적용
- SO-101 관절 위치 및 속도 발행
- 큐브 위치 및 자세 발행
- SO-101 초기 HOME 자세 설정
- 관절별 제어 게인 및 최대 Effort 설정
- 시뮬레이션 재시작 시 제어 상태 초기화

| 구분 | 설정값 |
|---|---|
| SO-101 Prim Path | /so101_new_calib |
| Cube Prim Path | /World/Cube |
| Arm Kp | 150.0 |
| Arm Kd | 6.0 |
| Arm Max Effort | 10.0 |
| Gripper Kp | 8.0 |
| Gripper Kd | 0.4 |
| Gripper Max Effort | 2.0 |

구현 파일: `integration/so101_integration_bridge.py`

#### Part B-1 적재 환경 및 경로점 보정

통합 미션에서 Duckiebot 적재함 높이에 맞춰 Part B-1의 환경 설정 및 경로점을 수정하였다.

| 수정 항목 | 수정 전 | 수정 후 |
|---|---:|---:|
| 적재함 바닥 높이 | 0.03 m | 0.0307 m |
| 적재 위치 Z좌표 | 0.052 m | 0.0527 m |
| shoulder_lift | 1.49° | 1.44° |
| elbow_flex | 8.03° | 7.79° |
| wrist_flex | 80.54° | 80.83° |

관절 각도 보정은 place 및 release 단계에 동일하게 적용하였다.

수정 파일:

- `ros2_ws/src/so101_b1/config/b1_scene.yaml`
- `ros2_ws/src/so101_b1/config/waypoints.yaml`

#### 최종 통합 USD 구성

Duckiebot과 SO-101을 동일한 Isaac Sim 장면에 구성하고 최종 통합 미션 장면을 저장하였다.

파일:

```text
part_a/scenes/integration_mission.usd
```

기존 SO-101 장면의 로컬 절대 경로를 저장소 기준 상대 경로로 변경하였다.

```text
../../isaac/scenes/so101_b1_scene.usd
```

상대 경로 수정 후 USD 외부 의존성 검사를 수행하였으며, 현재 실행 환경에서 미해결 경로가 없는 것을 확인하였다.

다만 외부 재질 및 텍스처를 포함한 다른 PC에서의 실행 호환성은 추가 검증이 필요하다.

#### GitHub 변경 사항 관리

최종 통합 미션 관련 파일 4개를 `feat/integration-mission` 브랜치에 추가하였다.

- `integration/so101_integration_bridge.py`
- `part_a/scenes/integration_mission.usd`
- `ros2_ws/src/so101_b1/config/b1_scene.yaml`
- `ros2_ws/src/so101_b1/config/waypoints.yaml`

기존 `merge/all` 브랜치와의 YAML 파일 병합 충돌을 해결하고 최종 보정값을 유지하였다.

[PR #5: 통합 미션 최종 USD 및 SO-101 연동 코드 추가](https://github.com/ddoguma/robotics-ai/pull/5)

### 8.8 통합 미션 시험 결과

#### 8.8.1 정상 수행 시험

기존 정식 통합 미션 시험을 총 3회 수행하여 정상적인 미션 진행 여부를 확인하였다.

| 시험 ID | 초기 조건 | 실제 결과 | 성공 여부 | 실패 원인 |
|---|---|---|---|---|
| I-01 | 지정 출발 위치 및 방향 | 주행, 정지, 적재 및 완료 | 성공 | 없음 |
| I-02 | 지정 출발 위치 및 방향 | 주행, 정지, 적재 및 완료 | 성공 | 없음 |
| I-03 | 지정 출발 위치 및 방향 | 주행, 정지, 적재 및 완료 | 성공 | 없음 |

- 정식 정상 수행 시험 횟수: 3회
- 성공 횟수: 3회
- 실패 횟수: 0회
- 성공률: 100% (기존 정식 시험 3회 기준)

정상 시험에서는 적재 실패 및 타임아웃이 발생하지 않았다.

이후 2026년 12월 14일 최종 시연 영상 촬영을 위해 통합 미션을 추가 수행하였으며, Duckiebot 주행 및 정지, SO-101 큐브 적재, 적재 완료 후 LED blue 변경을 확인하였다.

최종 시연 준비 과정의 조정 및 재시도는 기존 정식 시험 3회의 성공률 산정에 포함하지 않았다.

#### 8.8.2 실패 및 Timeout 처리 시험

2026년 12월 14일 실패 대응 로직의 실제 동작 여부를 확인하기 위해 추가 시험을 수행하였다.

| 시험 ID | 시험 항목 | 시험 방법 | 예상 결과 | 실제 결과 | 판정 |
|---|---|---|---|---|---|
| F-01 | 적재 실패 | LOADING 상태에서 loaded=False 발행 | STOP 전환 및 LED red | STOP 전환 및 LED red 확인 | PASS |
| F-02 | Timeout | 도착 신호 발행 후 완료 신호 미발행 | 120초 후 STOP 전환 및 LED red | 약 120.03초 후 STOP 전환 및 LED red 확인 | PASS |

- 실패 처리 시험 횟수: 2회
- 예상 결과 충족 횟수: 2회
- 시험 결과: 2/2 PASS

적재 실패 및 Timeout 상황에서 Mission Manager가 STOP 상태로 전환하고 LED를 red로 변경하는 것을 확인하였다.

본 시험은 ROS 2 토픽을 이용한 신호 주입 방식으로 수행하였으며, 실제 물리적 적재 실패를 재현한 시험과는 구분한다.

### 8.9 실행 결과 및 증빙

#### Mission Manager 실행 결과

도착 신호 수신, LED green 변경, 적재 시작 신호 발행, 적재 완료 신호 수신 및 LED blue 변경을 확인하였다.

![Mission Manager](integration/images/terminal_1.png)

#### SO-101 실행 결과

적재 시작 신호를 수신하고 사전에 설정된 경로점을 따라 적재 동작을 수행한 후 완료 신호를 발행하였다.

![SO-101](integration/images/terminal_2.png)

#### Duckiebot 실행 결과

라인 추종 노드 실행 및 빨간 정지선 검출을 확인하였다.

![Duckiebot](integration/images/terminal_3.png)

일부 이전 실행 기록에는 노드 종료 과정에서 발생한 오류가 포함되어 있다. 이는 미션 수행 결과와 구분하여 기록하였다.

#### 최종 시연 소요 시간 측정

2026년 12월 14일 최종 시연 과정에서 각 ROS 2 노드의 로그 타임스탬프를 기준으로 단계별 소요 시간을 측정하였다.

| 측정 항목 | 소요 시간 |
|---|---:|
| Duckiebot 주행 및 정지 | 58.92초 |
| SO-101 적재 동작 | 59.31초 |
| Mission Manager 적재 시작부터 완료 신호 수신까지 | 61.84초 |
| 전체 미션 수행 | 약 120.85초 |
| 빨간 정지선 검출 후 도착 신호 수신 | 약 0.01초 |
| 도착 신호 수신 후 LED green 변경 | 약 0.07초 |
| 적재 완료 신호 수신 후 LED blue 변경 | 약 0.04초 |

각 측정값은 해당 노드의 로그 기록 시점을 기준으로 산출하였으며, 측정 구간이 일부 중첩될 수 있다.

#### Part B-1 단독 실행과 통합 실행 비교

| 구분 | 적재 소요 시간 |
|---|---:|
| Part B-1 단독 실행 | 21.1초 |
| 최종 통합 미션 실행 | 59.31초 |
| 소요 시간 차이 | 38.21초 |
| 소요 시간 비율 | 약 2.81배 |

통합 미션에서는 Part B-1 단독 실행에 비해 적재 소요 시간이 증가하였다.

통합 실행 시 Duckiebot 카메라 영상처리, SO-101 관절 제어, ROS 2 통신 및 Isaac Sim 렌더링이 함께 수행되므로 시뮬레이션 처리 부하가 증가할 가능성이 있다.

또한 실행 환경 점검 과정에서 Windows와 WSL 간 시간 차이 및 ROS 2 메시지 시간 간격의 변동이 관찰되었다.

다만 각 요인이 적재 시간 증가에 미친 영향을 개별적으로 측정하지 않았으므로 정확한 지연 원인으로 단정할 수 없다.

측정 결과는 ROS 2 로그 타임스탬프 기준이며, 실제 영상 재생 시간과 차이가 발생할 수 있다.

#### 실패 처리 실행 결과

적재 실패 신호를 발행한 경우 다음 동작을 확인하였다.

- 적재 실패 신호 수신
- LOADING에서 STOP 상태로 전환
- LED red 변경 성공

#### Timeout 처리 실행 결과

적재 완료 신호를 발행하지 않은 경우 다음 동작을 확인하였다.

- 적재 시작 후 약 120.03초 경과
- Timeout 발생
- STOP 상태로 전환
- LED red 변경 성공

이를 통해 정상 수행뿐만 아니라 실패 신호 및 완료 신호 미수신 상황에서도 Mission Manager의 오류 처리 로직이 동작하는 것을 확인하였다.

### 8.10 통합 미션 시연 영상

2026년 12월 14일 촬영한 최종 통합 미션 시연 영상이다.

[통합 미션 최종 시연 영상](https://drive.google.com/file/d/1FwvVwLsrUgq8Z2aegWF0a2AH5jG9_QdD/view?usp=sharing)

영상에는 다음 과정이 포함되어 있다.

1. Duckiebot 출발 및 검은 라인 추종
2. 빨간 정지선 검출 및 정지
3. LED green 변경
4. SO-101 큐브 집기 및 Duckiebot 적재함으로 이동
5. 큐브 적재 완료
6. LED blue 변경

영상은 링크를 통해 접근할 수 있으며, Google Drive에서 직접 재생되지 않는 경우 다운로드 후 재생할 수 있다.

### 8.11 결론 및 향후 개선 사항

Duckiebot의 자율주행과 SO-101의 자동 적재 기능을 ROS 2 기반 Mission Manager를 통해 연동하였다.

Part A의 라인 추종 노드에 도착 신호 발행 기능을 추가하여 Duckiebot과 Mission Manager 간의 통신을 구현하였다.

도착 신호, 적재 시작 신호 및 적재 완료 신호를 이용하여 각 로봇의 동작 순서를 제어하였으며, LED 색상 변경을 통해 미션 진행 상태를 확인할 수 있도록 구현하였다.

SO-101 Integration Bridge를 구성하여 Isaac Sim 내부의 관절 제어와 ROS 2 제어 노드를 연동하였다. 또한 Duckiebot 적재함 높이에 맞춰 Part B-1의 환경 설정 및 경로점을 보정하였다.

기존 정식 정상 수행 시험 3회에서 Duckiebot의 라인 추종 및 정지, SO-101의 큐브 적재, 적재 완료 후 LED blue 변경을 확인하였다.

추가로 적재 실패 신호 및 120초 Timeout 상황에 대한 시험을 수행하여 STOP 상태 전환과 LED red 변경이 정상적으로 동작하는 것을 확인하였다.

최종 통합 USD, SO-101 Integration Bridge 및 수정된 YAML 파일을 GitHub에 업로드하고 기존 통합 브랜치와의 병합 충돌을 해결하였다.

향후 개선 사항은 다음과 같다.

- 도킹 위치 및 방향 오차의 정량적 측정
- 실제 물리적 적재 실패 상황에 대한 추가 시험
- 적재 성공 여부를 큐브 위치 기반으로 검증하는 기능 개선
- 실패 후 자동 복구 및 재시작 기능 개선
- 통합 환경에서의 적재 지연 원인 분석 및 성능 최적화
- Windows와 WSL 간 시간 동기화 개선
- 노드 종료 과정의 예외 처리 개선
- 복원하여 저장한 SO-101 Integration Bridge의 재실행 검증
- 다른 PC에서의 통합 미션 실행 및 외부 에셋 호환성 검증
