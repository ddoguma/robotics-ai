# Part B-2: 실물 SO-101 ACT 모방학습 (R5)

큐브를 집어 상자에 넣는 작업을 손목 카메라 1대로 학습한 ACT 정책을 실물 SO-101 follower 팔에서 평가한 기록입니다.

## 결과 요약

| 구분 | 성공 / 시도 |
|---|---|
| 학습 위치 (P1~P5) | 2 / 10 |
| 새 위치 (N1, N2) | 0 / 5 |
| 전체 | 2 / 15 |

- 실패 13회: 안전 정지(통신 끊김) 9회, 파지 실패 4회
- 통신 끊김은 실행 중 전압 강하로 모터가 재부팅된 것으로 판단 (대기 4.8~4.9 V, 15회 모두 실행 중 4.0 V 이하 순간 있음)
- 끊긴 시도를 포함해 모든 시도를 기록했고, 다시 하거나 지운 시도는 없음
- 추가 시험 (2026-12-14, 9회, 본 평가와 합산하지 않음): 팔의 3→4, 4→5, 5→6번 모터 사이 케이블을 다시 꽂은 뒤 같은 조건으로 3/9 (학습 위치 3/7, 새 위치 0/2). 실패 6회는 안전 정지(통신 끊김) 4회, 파지 실패 2회. 끊김은 계속 발생했고 횟수가 적어 줄었다고 판단할 수 없음. 기록: `b2_eval_log.md` 4절, [`results/b2/b2_trials_add_1214.csv`](../results/b2/b2_trials_add_1214.csv)
- 시도별 기록과 판정 근거: [`results/b2/b2_eval_log.md`](../results/b2/b2_eval_log.md), [`results/b2/b2_trials.csv`](../results/b2/b2_trials.csv)

## 링크

- 학습 데이터: https://huggingface.co/datasets/yeonkk/so101_cube_to_box (30 에피소드)
- 모델 (30,000 step): https://huggingface.co/kwmin122/act_cube_to_box
- 평가 기록 (로그, 텔레메트리, 명령, 손목 카메라 프레임, 녹화): https://huggingface.co/datasets/kwmin122/eval_b2_act_cube_to_box
- 시연 영상 (휴대폰 촬영, 16 s): [`media/b2_T17_p5_success_phone.mp4`](../media/b2_T17_p5_success_phone.mp4). ACT 정책이 P5의 큐브를 집어 상자에 넣는 성공 장면

## 학습

- 정책: ACT (LeRobot), batch 8, 30,000 step, Colab T4
- 손실: 200 step 6.850 → 30,000 step 0.107 (l1 0.101, kld 0.001)
- 손실 기록: [`results/b2/train/run2_loss.csv`](../results/b2/train/run2_loss.csv). `run1_interrupted_loss.csv`는 11,200 step에서 중단된 첫 실행이며, 모델은 run2 결과입니다

![loss curve](../results/b2/train/loss_curve.png)

## 평가 조건

- 실행 장치: Jetson, LeRobot 0.4.2, PyTorch CPU 추론
- 카메라: 손목 카메라 1대, 640×480, 25 fps
- checkpoint: 30,000 step, `n_action_steps=100`
- 제한 시간: 60초 (모든 시도 동일)
- 성공 기준: 큐브가 상자 안에 있고 그리퍼가 큐브에서 떨어짐. 실행 중 사람 개입 없음
- 큐브 위치: 아래 사진. P1~P5는 학습 위치(탁자에 테이프 표시), N1·N2는 새 위치

![positions](../results/b2/positions_P1-P5_N1-N2.jpg)

## 실행 스크립트 (`real/b2/`)

| 파일 | 역할 |
|---|---|
| `eval.sh` | `lerobot-record`로 정책을 1 에피소드 실행 |
| `act_telemetry_record.py` | `lerobot-record`를 감싸 프레임·명령·모터 텔레메트리를 별도 저장 (실행이 끊겨도 기록이 남음) |
| `eval3.sh` | `eval.sh`와 같되 위 래퍼로 실행 |
| `run_main.sh` | 시작 자세 확인 후 `NSTEPS=100 TLIMIT=60`으로 `eval3.sh` 실행, 실행 뒤 요약 출력 |

```bash
bash ~/run_main.sh main01_p1
```
