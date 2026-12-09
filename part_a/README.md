# Part A. Duckiebot 자율주행 및 도킹

## 1. 프로젝트 개요

Isaac Sim 환경에서 Duckiebot의 전방 카메라 영상을
기반으로 검은색 라인을 추종하고, 빨간색 정지선을
인식하면 자동으로 정지하는 시스템을 구현하였다.

ROS 2 기반의 고수준 및 저수준 모터 제어,
카메라 영상 수신, LED 색상 제어 기능을 구현하였다.

자율주행 과정에서는 로봇의 Ground Truth 위치를
사용하지 않고 카메라 영상만을 사용한다.

## 2. 개발 환경

| 항목 | 환경 |
|---|---|
| Simulator | NVIDIA Isaac Sim 5.1.0 |
| OS | Windows 10 / WSL2 Ubuntu 22.04 |
| ROS | ROS 2 Humble |
| GPU | NVIDIA RTX 3060 12GB |
| Language | Python |
| OpenCV | 4.5.4 |
| Camera | RGB 480 x 240 |

## 3. 디렉터리 구조

```text
part_a/
├── assets/
│   └── duckiebot_description/
├── scenes/
│   ├── duckiebot_straight.usd
│   └── duckiebot_curve.usd
├── scripts/
│   ├── line_detection.py
│   ├── line_follower.py
│   └── duckie_led_service.py
├── results/
│   └── test_results.md
└── README.md
```

assets와 scenes는 로컬 개발 환경의 구조이다.
외부 모델의 재배포 권한 확인 전까지 GitHub에는
직접 작성한 코드와 문서를 우선 공개한다.

## 4. 구현 기능

- Duckiebot URDF 모델의 Isaac Sim 변환
- Differential Drive 기반 이동 제어
- 좌우 바퀴 개별 속도 제어
- 전방 RGB 카메라 영상 송신
- 적재함 및 상태 표시 LED 구성
- ROS 2 기반 LED 색상 변경 서비스
- OpenCV 기반 검은색 라인 추종
- 빨간색 정지선 감지 및 자동 정지
- 라인 유실 및 카메라 입력 중단 시 정지

## 5. ROS 2 인터페이스

| 이름 | 타입 | 기능 |
|---|---|---|
| /duckie/cmd_vel | geometry_msgs/msg/Twist | 고수준 모터 제어 |
| /duckie/wheel_cmd | sensor_msgs/msg/JointState | 저수준 바퀴 제어 |
| /duckie/camera/image_raw | sensor_msgs/msg/Image | 카메라 영상 |
| /duckie/led/red | std_srvs/srv/Trigger | 빨간색 LED |
| /duckie/led/green | std_srvs/srv/Trigger | 초록색 LED |
| /duckie/led/blue | std_srvs/srv/Trigger | 파란색 LED |
| /clock | rosgraph_msgs/msg/Clock | 시뮬레이션 시간 |

바퀴 관절 이름:
- left_wheel_hinge
- right_wheel_hinge

## 6. 자율주행 알고리즘

1. 전방 카메라 RGB 영상 수신
2. 영상 하단 40%를 ROI로 설정
3. Grayscale 변환 및 역이진화
4. Morphological Opening으로 노이즈 제거
5. 가장 큰 윤곽선의 중심점 계산
6. 영상 중심과 라인 중심의 오차 계산
7. P 제어를 이용한 선속도 및 각속도 결정
8. HSV 기반 빨간색 정지선 검출
9. 정지선 검출 조건 만족 시 자동 정지

### 제어 파라미터

| 파라미터 | 값 |
|---|---|
| 기본 선속도 | 0.05 m/s |
| P 제어 게인 | 1.5 |
| 최대 각속도 | 1.0 rad/s |
| 검은색 이진화 임계값 | 70 |
| 최소 윤곽선 면적 | 100 px² 초과 |
| 빨간색 픽셀 비율 | 0.08 초과 |
| 정지선 연속 검출 | 3프레임 |
| 카메라 Watchdog | 0.5초 |

### 주행 상태

- FOLLOWING: 라인 추종
- LINE LOST: 라인 유실 및 정지
- DOCKED: 정지선 검출 및 정지 유지

DOCKED 상태는 노드가 재시작되기 전까지 유지된다.

## 7. 실행 방법

### 7.1 Isaac Sim 실행

실습실 Windows CMD에서 실행한다.

```cmd
C:\isaacsim\ros2_tools\run_isaac_ros2.bat
```

위 배치 파일은 실습실에 구성된 실행 환경을 기준으로 한다.

로컬 scenes 폴더의 직선 또는 곡선 USD를 열고
MotorGraph와 CameraGraph가 활성화되어 있는지 확인한다.

자율주행 시 WheelGraph는 비활성화한다.
두 모터 제어 그래프를 동시에 사용하지 않는다.

### 7.2 ROS 2 환경 설정

WSL Ubuntu 터미널에서 실행한다.

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
```

Isaac Sim에서 Play를 누른 후 토픽을 확인한다.

```bash
ros2 topic list --no-daemon
```

### 7.3 라인 검출 테스트

저장소의 루트 디렉터리에서 실행한다.

```bash
python3 part_a/scripts/line_detection.py
```

### 7.4 자율주행 실행

라인 검출 테스트를 종료한 후 실행한다.

```bash
python3 part_a/scripts/line_follower.py
```

다음 디버그 화면을 통해 주행 상태를 확인할 수 있다.

- Duckiebot Autopilot
- Black Line Mask
- Red Stop Mask

종료 시 Isaac Sim의 Stop 버튼을 누르거나
제로 속도 명령을 전송하여 정지 상태를 확인한다.

### 7.5 LED 서비스 실행

Isaac Sim의 Window > Script Editor를 열고
duckie_led_service.py의 전체 코드를 실행한다.

서비스는 Isaac Sim 재시작 시 다시 실행해야 한다.

```bash
ros2 service call /duckie/led/red std_srvs/srv/Trigger "{}"

ros2 service call /duckie/led/green std_srvs/srv/Trigger "{}"

ros2 service call /duckie/led/blue std_srvs/srv/Trigger "{}"
```

## 8. 모터 제어 테스트

### 고수준 제어

MotorGraph 활성화, WheelGraph 비활성화 상태에서 실행한다.

```bash
ros2 topic pub --rate 10 /duckie/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.05}, angular: {z: 0.0}}"
```

### 저수준 제어

MotorGraph 비활성화, WheelGraph 활성화 상태에서 실행한다.
그래프 활성화 변경 후 필요하면 씬을 저장하고 Isaac Sim을
재시작한다.

```bash
ros2 topic pub --rate 10 /duckie/wheel_cmd sensor_msgs/msg/JointState "{name: ['left_wheel_hinge', 'right_wheel_hinge'], velocity: [3.0, 3.0]}"
```

테스트 종료 후 각 제어 인터페이스에 제로 속도를 전송한다.

## 9. 테스트 결과

상세 결과는 results/test_results.md를 참고한다.

## 10. 통합 미션 연계

Part A는 카메라 기반 자율주행과 정지선 검출을 담당한다.

통합 담당자는 ROS 2 모터 제어 및 LED 서비스를
활용하여 전체 미션을 구성할 수 있다.

- 도킹 완료 후 초록색 LED 변경
- 적재 완료 후 파란색 LED 변경
- /mission/arrived 및 /mission/loaded 신호 연계

현재 line_follower.py는 내부 DOCKED 상태까지 구현되어 있다.
미션 완료 신호 발행 및 전체 상태 전이는 통합 단계에서
추가 연동이 필요하다.

실제 적재를 위한 정지 위치 허용 오차와 적재함 위치는
SO-101 담당자와 함께 검증해야 한다.

## 11. 모델 출처

Duckiebot 모델은 Duckietown Project의 모델을 기반으로 한다.

- Source: https://github.com/duckietown/duckietown-sim-server
- Website: https://www.duckietown.org/
- Terms: https://www.duckietown.org/terms-of-use

본 프로젝트는 대학 수업의 교육 목적으로 진행되었다.
외부 모델 및 변환된 에셋에는 원본의 이용 조건이 적용된다.
