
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
- Operating Environment: Ubuntu (WSL2)

### 8.3 실행 순서

Isaac Sim에서 통합 미션 장면을 열고 ROS 2 Bridge가 활성화되어 있는지 확인한다.

Duckiebot과 SO-101을 지정된 초기 위치에 배치한다.

#### Terminal 1: Mission Manager 실행

통합 미션 프로젝트의 최상위 폴더에서 실행한다.

```bash
source /opt/ros/humble/setup.bash
python3 integration/mission_manager_node.py
```

#### Terminal 2: SO-101 제어 노드 실행

Part B-1 프로젝트 폴더에서 실행한다.

```bash
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
ros2 launch so101_b1 b1_sim.launch.py
```

#### Terminal 3: Duckiebot 라인 추종 노드 실행

통합 미션 프로젝트의 최상위 폴더에서 실행한다.

```bash
source /opt/ros/humble/setup.bash
cd part_a/scripts
python3 line_follower.py
```

Mission Manager와 SO-101 제어 노드가 준비된 상태에서 Duckiebot 주행을 시작한다.

빨간 정지선 검출, LED green 변경, 큐브 적재 및 LED blue 변경 여부를 확인한다.

※ 실행 경로 및 명령어는 최종 통합 환경에서 재확인한다.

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

Part A 수정 사항은 기존 팀원 코드와 구분하기 위해 별도의 브랜치에서 관리한다.

### 8.8 통합 미션 시험 결과

동일한 통합 미션을 총 3회 수행하여 정상적인 미션 진행 여부를 확인하였다.

| 시험 ID | 초기 조건 | 실제 결과 | 성공 여부 | 실패 원인 |
|---|---|---|---|---|
| I-01 | 지정 출발 위치 및 방향 | 주행, 정지, 적재 및 완료 | 성공 | 없음 |
| I-02 | 지정 출발 위치 및 방향 | 주행, 정지, 적재 및 완료 | 성공 | 없음 |
| I-03 | 지정 출발 위치 및 방향 | 주행, 정지, 적재 및 완료 | 성공 | 없음 |

- 총 시험 횟수: 3회
- 성공 횟수: 3회
- 실패 횟수: 0회
- 성공률: 100% (3회 시험 기준)

정상 시험에서는 적재 실패 및 타임아웃이 발생하지 않았다. 실패 대응 로직은 구현하였으나 별도의 실패 유도 시험은 수행하지 않았다.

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

### 8.10 통합 미션 시연 영상

[통합 미션 최종 시연 영상](https://drive.google.com/file/d/1FwvVwLsrUgq8Z2aegWF0a2AH5jG9_QdD/view?usp=sharing)

### 8.11 결론 및 향후 개선 사항

Duckiebot의 자율주행과 SO-101의 자동 적재 기능을 ROS 2 기반 Mission Manager를 통해 연동하였다.

Part A의 라인 추종 노드에 도착 신호 발행 기능을 추가하여 Duckiebot과 Mission Manager 간의 통신을 구현하였다.

도착 신호, 적재 시작 신호 및 적재 완료 신호를 이용하여 각 로봇의 동작 순서를 제어하였으며, LED 색상 변경을 통해 미션 진행 상태를 확인할 수 있도록 구현하였다.

총 3회의 정상 통합 미션 시험에서 Duckiebot의 라인 추종 및 정지, SO-101의 큐브 적재, 적재 완료 후 LED blue 변경을 확인하였다.

향후 개선 사항은 다음과 같다.

- 도킹 위치 및 방향 오차의 정량적 측정
- 적재 실패 및 타임아웃 상황에 대한 추가 시험
- 실패 후 자동 복구 및 재시작 기능 개선
- 노드 종료 과정의 예외 처리 개선
