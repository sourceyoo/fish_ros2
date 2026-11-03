# 전진 속도 융합 — MPU9250 적분 + 차압(요 보정) (2026-11-04)

오프라인 분석(견인 시험 기반, 사용자 제공)을 **우리 로그로 1e-9까지 그대로 재현**했고, 그 분석의
모든 정의를 아래에 적는다. 실시간 노드는 이 문서를 명세로 만든다. 스크립트와 정답은
`scripts/fusion/` 에 있다.

## 0. 재현 결과 — 전부 통과

| 단계 | 입력 | 결과 |
|---|---|---|
| 원본 로그 지문 | `log_csv/fish_log_20261020_180826.csv` | sha256 `cb5a11c4…3445c9` = `rebuild_metadata.json` 과 일치 |
| 특징 추출 재구성 | 원본 전체 로그 → `rebuild_fusion_fixture.py` | `PASS` ×2 (imu_curve 1e-9, 압력 1e-8) |
| 융합 재현 | 재구성 fixture → `verify_fusion_replay.py` | 54점, 최대 오차 3.7e-15 m/s, **Run 25 @ 1.17 s = 0.2573315571** |

즉 "Run 25" = `L09_E023` = 10-20 로그 **Run_id 25**(straight 40 %, 2 s), `L09_E016` = Run_id 18
(**dive** 40 %, 3 s — Scenario 2). 명령 시각 = AUTO RUN 첫 행(`start_s`)이고 fixture 의 시간축은 그 기준이다.

실행법 (pandas·scipy 는 사용자 site-packages 에 pip 로 설치했다 — apt 가 아니라 `~/.local`):
```bash
cd ~/ros2_ws/scripts/fusion
python3 rebuild_fusion_fixture.py                              # 발췌 CSV 로
python3 rebuild_fusion_fixture.py --raw-csv ../../log_csv/fish_log_20261020_180826.csv
python3 verify_fusion_replay.py --fixture rebuilt_fusion_fixture.json --candidate <내 출력.csv>
```
후보 CSV 열: `event_id,time_after_command_s,fused[,mpu,pressure_heldout]`, 허용 1e-6 m/s.

## 1. 파이프라인 정의 (`rebuild_fusion_fixture.py` 를 읽은 그대로)

### 1.1 압력 D0
- 입력은 **`P*_cal`**(노드가 대기압 영점을 뺀 값). `P*_raw − P*_cal` 이 세션 대기 오프셋
  `air_offset_mbar` 와 0.021 mbar 안에서 같아야 그 샘플을 쓴다(영점이 중간에 바뀌지 않았다는 검사).
- **구동별 센서별 영점 3개** = RUN 시작 전 1 s 동안(`M4 ≤ 1000`, `RPM == 0`, 새 `Hydro_Seq`)의
  `P*_cal` **중앙값**. 노드의 wet zero(≥2 s 정지 구간 중앙값, 1개)와 다르다 — 영점차 ≈ 0.02 mbar.
- 자세 수압차 `hydro = −ρg/100 · (up · Δ)`, Δ = (0.1768, 0, 0) m (앞 포트). up 은 roll/pitch 로.
  역시 **시작 전 중앙값을 뺀 값**만 쓴다(절대값이 아니라 변화분).
- `D0 = z0 − (z1+z2)/2 − (hydro − hydro_pre)`.
- 샘플 선별: RUN 안(`start ≤ t ≤ last_on`), 자세 유효, `M4 > 1000`, `RPM > 0`, 잠김
  (`min(P*_cal) > 2`, 옆 포트 평균 > 3 mbar), 150 ms 넘는 공백에서 그룹을 끊는다.

### 1.2 요(yaw) 진폭 Ω 와 위상 φ — **구동 전체로 한 번 맞추는 상수**
- 꼬리 박자 주파수: `MPU_GY`(RUN+0.2 s 이후)의 FFT 피크(0.8~15 Hz)를 씨앗으로, RUN+0.25 ~ end−0.15 s
  구간에서 `[1, t, sin, cos]` 최소제곱 잔차를 최소화해 정밀화. 10-20 두 구동: **3.97 / 3.93 Hz**.
- 그 주파수로 **nRF `GY`**(= 몸체 yaw 각속도, 도/초)를 같은 설계행렬로 맞춰
  `Ω = hypot(c_sin, c_cos)` [rad/s], `φ0 = −atan2(c_sin, c_cos)`, `φ(t) = 2πf(t−start) + φ0`.
  Ω = 2.098 / 2.030 rad/s. **기본파 진폭**이라 √2·RMS 보다 조금 작다.
- `D = D0 + c0·Ω² + c1·Ω²cos2φ + c2·Ω²sin2φ`, c = (0.3190, 0.1677, 0.2390) (10-20 제외 held-out 계수).
  `mean_only` 모드는 c1·c2 항을 0 으로.

### 1.3 v_imu
- `/raw/imu_mpu9250` 가속도(이미 nRF 칩축) → 몸체 FLU `(−z, −x, +y)` → 정렬행렬
  `mpu_to_xiao_flu`(**3.20°**, 축 FLU (−0.61, −0.77, −0.19) — 견인 시험에서) → ×g.
- EKF (Yaw, Pitch, Roll) 를 scipy `'ZYX'`(intrinsic) 오일러로 그대로 사용. **pitch 부호 변환 없음.**
- 10 ms 격자로 선형보간. `body = acc − g·up_body`, 시작 전 −0.45~−0.10 s **중앙값을 뺌**(바이어스).
- 월드로 회전해 t=0 부터 사다리꼴 적분. **레버암 속도항** `R·(ω × r)` 추가 (r = MPU→XIAO
  (−3.46, −0.15, +1.51) cm, ω 는 EKF 자세 차분, Savitzky–Golay 11/2 평활). 시작 자세의 수평 전진
  방향에 투영.

### 1.4 융합 (`verify_fusion_replay.py`)
- 압력 샘플 시각마다: `imu` = 직전 1 s 창의 v_imu(구간선형) **정확 적분**으로 `sign(∫v)·√(mean v²)`;
  `d` = 1 s 창의 D(구간선형) 적분 평균; `p = sign(d)·√(200|d| / (997·1.9))`.
- `dt = min(2×통상, t − t_prev)`(첫 dt = 통상 = 중앙값), `α = 1 − e^(−dt/0.25)`;
  `p ≥ 0` 일 때만 `corr += α(p − imu − corr)`; `fused = imu + corr`. 평가는 RUN+1 s 부터.
- 1/√1.9 = 0.7255 가 곧 `hydro_estimator_node` 의 `speed_k` 다 (지금 1.0, 미보정).

## 2. 실시간으로 옮길 때 무엇이 얼마나 달라지나 (10-20 두 구동, fused RMS 차이)

| 변형 | E023 (2 s) | E016 (3 s) | 판단 |
|---|---|---|---|
| 정렬행렬을 내 중력 Kabsch 5.3° 로 | 0.0007 | 0.0008 | 무시 — 시작 전 바이어스 차감이 정적 오정렬을 흡수 |
| 정렬 없음 | 0.0005 | 0.0067 (최대 0.038) | 자세가 많이 바뀌는 구동에서만 보임 |
| 레버암 항 제거 | 0.0004 | 0.0109 (최대 0.040) | 넣는다 — `/filtered/angular_rate` 로 싸다 |
| Ω 를 RUN 첫 0.5 s 의 √2·RMS 로 | 0.0131 | 0.0176 | **가장 큰 항목** — 5 % 수준 |
| Ω 를 RUN 첫 1.0 s 의 √2·RMS 로 | 0.0135 | 0.0013 | 1 s 뒤면 대체로 수렴 |
| 위상항 켬/끔 | 0.0016 | 0.0003 | 이 두 구동에선 무의미 → **기본 꺼짐** 유지 |

결론: 실시간판은 (1) 정렬은 견인 3.2° 행렬을 그대로(내 5.3° 측정은 중력 기준이라 축이 다르지만
결과 차이 0.001 m/s), (2) 레버암 항 포함, (3) Ω 는 RUN 시작부터의 **인과적 추정**(RMS 또는 RPM
주파수 고정 사인 피팅)으로 두고 1 s 지나기 전엔 IMU 예측만, (4) 위상항은 파라미터로 꺼둠.
예상 오차 ≈ 0.015 m/s — 오프라인 융합의 구동별 MAE 0.029 m/s 안쪽이다.

### 바로 적용 가능한 것 (노드 없이)
- `speed_k` 기본값 1.0 → **0.7255** (= 1/√1.9). 이것만으로 `Speed_wz` 가 절대 속도가 된다.
- `hydro_estimator_node` 의 `lever_x_m` 0.176 → 0.1768 (CAD 값; 차이 0.5 %).

## 3. 알고 넘어갈 것
- `imu_curve` 는 시작 전 0.5 s 자세·가속도가 필요하다 → 실시간에선 WAIT 창(State 1)이 그 역할.
  **MANUAL 에는 출발점이 없어 NaN.**
- 이 fixture 는 pitch 부호(우리 로봇 + = 기수 아래)를 바꾸지 않고 scipy ZYX 에 넣는다. 재현이
  1e-9 로 맞으므로 **그대로 따른다** — 노드에서도 EKF 각도를 같은 규약으로 회전행렬에 넣는다.
- 분석의 Ω·φ 는 구동이 끝난 뒤 전체를 보고 맞춘 것이라 실시간 추정과 정의가 다르다. 그래서 위
  표의 Ω 항목이 실시간 오차의 주성분이다.
- numpy 가 사용자 site 에 2.5.4 로 올라갔다(pip 설치 부작용). `rclpy` import 는 확인했다.

## 4. 구현 (2026-11-04, 같은 날)

| 것 | 위치 | 검증 |
|---|---|---|
| ① `speed_k` 1.0 → 1/√1.9 = 0.7255 | `hydro_estimator_node.cpp` 기본값 | — (`Speed_wz` 배율만 바뀜; Ω² 항은 없음) |
| ②③ `speed_fusion_node` | `src/speed_fusion_node.cpp`, launch 9번째, CSV 78~85열 | 아래 |
| 파이썬 거울 | `scripts/fusion/speed_fusion_rt.py` | fixture 와 **1e-13** (Ω·φ 고정, `--fixture-yaw`) |
| 토픽 재생기 | `scripts/fusion/replay_excerpt_to_node.py` | 노드 ↔ 거울 RMS ≤ 0.004 m/s, 출력 점 수 동일 |

검증 사슬: fixture(정답) ← 거울(인과, 1e-13) ← 노드(재생, 0.004). 수식을 바꿀 때는 이 순서를 거꾸로 밟지
말 것 — **거울을 먼저 고쳐 fixture 로 대조하고 노드로 옮긴다.**

실시간(완전 인과) 모드의 정답 대비 차이 (거울 실측):

| | E023 (straight 2 s) | E016 (dive 3 s) |
|---|---|---|
| 첫 출력 시각 | 1.34 s (정답 1.12) | 1.33 s (정답 1.13) — Ω 준비 0.25 s + 2샘플 |
| `V_press` 최대 차 | 0.010 | 0.015 |
| `V_fused` 차 (처음 3점 제외 RMS) | 0.010 | 0.026 |
| `V_fused` 첫 점 차 | +0.025 | **−0.117** — 상보필터가 corr=0 에서 다시 출발하는 과도, 1 s 뒤 0.02 |

노드 검증 절차 (하드웨어 없이, 서비스 꺼진 상태):
```bash
cd ~/ros2_ws && source install/setup.bash && export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
install/fish_robot_pkg/lib/fish_robot_pkg/speed_fusion_node &     # ros2 run 으로 띄우면 kill 이 자식을 못 죽여 고아가 남는다
cd scripts/fusion && python3 replay_excerpt_to_node.py --event L09_E023 && python3 replay_excerpt_to_node.py --event L09_E016
kill %1
```
고아 확인: `ls -l /proc/*/exe 2>/dev/null | grep speed_fusion_node` — 비어 있어야 한다. 두 노드가 같이 돌면
출력이 **정확히 2배**로 찍힌다 (11-04 실측: 66 = 2×33).

### 물에서 처음 볼 것
- `V_press` 가 `Speed_wz` 와 달리 **양수**로 나오는지 (10-20 로그에선 −0.33 → +0.22).
- `Omega2` 가 3.5~4.5 (Ω ≈ 2 rad/s) 근처로 수렴하는지 — 꼬리 박자가 바뀌면 같이 바뀐다.
- `V_fused` 와 영상 속도 — MAE 0.03 m/s 수준이면 분석과 같다.
