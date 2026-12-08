# robotics-ai
# Robotics AI 프로젝트 — 통합 미션 (R6)

Isaac Sim 시뮬레이션 환경에서 **Duckiebot 라인 추종 주행(Part A)**과 **SO-101 경로점 Pick-and-Place 적재(Part B-1)**를 사람 개입 없이 1~5단계까지 자동으로 연동하는 상태 관리(`mission_manager`) 및 검증 문서입니다.

---

## 1. 미션 수행 흐름 (1~5단계)

1. **출발:** 출발 지점에서 검은 라인을 검출합니다.
2. **라인 추종 및 정지:** 검은 라인을 따라 적재 구역까지 주행한 뒤 빨간 정지선을 검출하면 도킹 허용 범위 내에 정지합니다.
3. **도착 알림:** Duckiebot LED를 `green`으로 전환하고 도착 신호(`/mission/arrived`)를 발행합니다.
4. **큐브 적재:** 도착 신호를 확인한 `mission_manager`가 `/mission/start_load`를 발행하면, SO-101이 경로점 기반 Pick-and-Place로 큐브를 집어 Duckiebot 적재함에 내려놓고 그리퍼를 분리한 뒤 적재 완료 신호(`/mission/loaded`)를 발행합니다.
5. **미션 완료:** `/mission/loaded` 수신을 확인한 뒤에만 Duckiebot LED를 `blue`로 전환합니다.

---

## 2. ROS 2 인터페이스(신호) 규격표

| 구분 | 토픽 / 서비스 이름 | 메시지 / 서비스 타입 | 발행(요청) | 구독(응답) | 역할 및 사용 시점 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| 토픽 | `/mission/arrived` | `std_msgs/msg/Bool` (`data: true`) | Duckiebot 주행 노드 (Part A) | `mission_manager` | 정지선 앞 도킹 허용 범위 정지 시 1회 발행 |
| 토픽 | `/mission/start_load` | `std_msgs/msg/Bool` (`data: true`) | `mission_manager` | SO-101 제어 노드 (Part B-1) | 도착 신호 확인 후 경로점 적재 시작 지시 |
| 토픽 | `/mission/loaded` | `std_msgs/msg/Bool` (`data: true`) | SO-101 제어 노드 (Part B-1) | `mission_manager` | 큐브 적재 및 그리퍼 분리 완료 후 1회 발행 |
| 토픽 *(또는 서비스)* | `/duckie/led_cmd` *(또는 `/duckie_led_control`)* | `std_msgs/msg/String` (`"green"`, `"blue"`, `"red"`) | `mission_manager` | Duckiebot LED 제어 노드 | 도착 시 `"green"`, 적재 완료 후 `"blue"`, 오류/정지 시 `"red"` |

---

## 3. 상태 전이 다이어그램 및 예외 처리 규칙

```mermaid
stateDiagram-v2
    [*] --> WAIT_ARRIVAL : 미션 시작 (라인 검출 및 주행)

    WAIT_ARRIVAL --> LOADING : /mission/arrived (true)\n[LED: green, /mission/start_load 발행]
    WAIT_ARRIVAL --> WAIT_ARRIVAL : /mission/loaded 수신\n[순서 오류 -> 무시 및 로그]
    WAIT_ARRIVAL --> STOP : 라인 이탈 / 주행 실패\n[LED: red, 정지]

    LOADING --> DONE : /mission/loaded (true)\n[LED: blue, 미션 완료]
    LOADING --> LOADING : /mission/arrived 중복 수신\n[중복 신호 -> 무시 및 로그]
    LOADING --> STOP : 적재 타임아웃(20s 초과) 또는 실패\n[LED: red, 정지]

    DONE --> DONE : 추가 도착/적재 신호 수신\n[완료 후 중복 신호 -> 무시]
    DONE --> [*]
    STOP --> [*]
