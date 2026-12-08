# robotics-ai
### 3. 통합 미션(R6) 상태 전이 다이어그램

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
