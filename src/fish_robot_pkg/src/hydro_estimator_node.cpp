// =============================================================================
//  hydro_estimator_node.cpp
//
//  역할 : 압력 3채널에서 **수심**과 **전진 속도**를 만드는 노드. 둘 다 구현돼 있다.
//         수심 = 좌우 정압 평균 (자세와 무관), 속도 = 피토-정압 차압 (자세 보정 필요).
//         다만 속도의 절대 기준(q_offset)과 배율(speed_k)은 **물속 실측으로만** 정해진다 —
//         그전까지 속도는 상대값이고, 플래그와 기동 경고가 그것을 알린다.
//
//   [입력] /sensor/pressure_raw    (Float32MultiArray[6]) 절대압 3채널[mbar] + 온도 3채널[°C], 약 19Hz (2026-09-19, 종전 11Hz)
//          /filtered/attitude_ekf (Vector3)              순수 자세[도] — 100Hz, 링버퍼로 지연 보정
//          /rc/status             (Int32MultiArray[5])   버튼 (btn1 롱프레스 = 대기압 재영점)
//          /sensor/tail_rpm       (Int32)                포트 배정 뒤바뀜 감시용
//          /raw/imu_6dof          (Imu)                  자이로 크기[도/초] — 대기창 정지 판정용
//          /auto/state            (Int32)                100*시나리오ID + 상태. **상태만 쓴다(% 100)**:
//                                                        0 IDLE/1 WAIT/2 RUN — 대기창 영점의 수집·확정 시점
//   [출력] /filtered/hydro             (Float32MultiArray[15]) 아래 배열 규격 참조
//          /sensor/pressure_calibrated (Float32MultiArray[3]) 대기압 영점 제거된 게이지압[mbar]
//   [서비스] /hydro/zero_atm (std_srvs/Trigger)  대기압 영점 재포착 (공기 중)
//            /hydro/zero_q   (std_srvs/Trigger)  물속 정지 동압 영점
//
//  ── 왜 새 노드인가 ──────────────────────────────────────────────────────────
//  기존 파이프라인은 게이지 mbar에서 끝난다. mbar->m 변환이 실행 노드 어디에도
//  없었다 (press_char.py 의 MBAR_TO_MM 만 존재, 오프라인 전용). 그 변환을
//  state_estimation_ekf_node 에 얹지 않은 이유는 그 노드가 이미 1600줄에
//  자세 경로를 쥐고 있어서다. 수심/속도 필터를 튜닝하다 죽으면 자세까지 죽는다.
//
//  ── 압력 서브시스템 전체를 이 노드가 소유한다 (2026-08-21 이관) ────────────
//  대기압 영점과 /sensor/pressure_calibrated 는 원래 state_estimation_ekf_node 에
//  있었다. 거기 있던 이유는 없다 — 2026-08-17 Mahony -> EKF 이관 때 옛 노드의
//  세간이 통째로 딸려온 것이고, **압력은 EKF 상태벡터에 들어가지도 않는다**
//  (상태는 쿼터니언과 자이로 바이어스뿐). 같은 프로세스에 세 들어 살던 셈이다.
//
//  그대로 뒀다면 같은 일을 하는 영점이 시스템에 둘이 되고, btn1 롱프레스가
//  둘 중 하나만 다시 잡아 "btn1 길게 = 대기압 재영점" 규약이 절반만 참이 된다.
//  그래서 영점·발행·버튼을 한 덩어리로 여기로 옮겼다. 얻은 것:
//    - 영점이 하나다
//    - EKF의 물속 respawn 버그가 패치가 아니라 삭제로 사라진다 (아래 collect_atm 참조)
//    - 채널이 죽었다 살아나면 그냥 복구된다 (EKF의 press_ch_alive_ 는 영구 래치였다)
//    - EKF 노드가 자세만 하게 된다
//  /sensor/pressure_calibrated 는 토픽 이름·형식·의미를 그대로 유지하므로
//  data_logger_node(CSV 17~19열)는 손댈 필요가 없다. **발행자는 반드시 하나여야
//  한다** — EKF 쪽 발행은 같은 커밋에서 제거했다.
//
//  원시본(/sensor/pressure_raw)을 입력으로 쓰는 이유는 그 안에 온도가 함께 오기
//  때문이다. 2차 온도보상을 붙일 자리가 여기 말고는 없다.
//
//  ── 수심이 자세와 무관한 이유 (근사가 아니라 정확히) ────────────────────────
//  압력은 깊이에 선형이므로 **두 정압 포트의 산술평균 = 두 점의 기하학적 중점의
//  압력**이다. 좌우가 ±y 대칭이면 롤이 정확히 상쇄되고(한쪽 −3cm면 반대쪽 +3cm),
//  둘이 같은 x면 피치는 공통으로 움직인다. 그래서 이 노드는 수심을 내는 데
//  /filtered/attitude 를 구독조차 하지 않는다. IMU가 빠져 있어도 수심은 나온다.
//  ※ 정압 포트가 하나만 살아남으면 이 성질이 깨진다 → 플래그로 알린다.
//  ※ 앞(정체압) 포트는 정면을 향해 동압이 섞이므로 **수심에 쓰면 안 된다**
//    (빨리 갈수록 깊다고 착각한다). 속도 단계에서 쓴다.
//
//  ── 속도: 피토-정압 차압 ────────────────────────────────────────────────────
//  앞 포트는 정면을 향해 물이 그 앞에서 멈추므로 전압(정압+동압)을, 옆 포트는
//  흐름과 나란해 정압만 읽는다. 그 차이가 동압이다.
//
//    q_raw = P_front − mean(P_left, P_right)        ← 원시 절대압. **대기압 영점 불필요**
//    q     = q_raw − dP_hydro − q_offset
//    v     = k · sign(q) · sqrt(2|q| / rho)
//
//  q 가 대기압 영점을 안 쓰는 이유: 채널별 대기압 오프셋은 차압에 **상수**로만
//  들어가고 그건 전부 q_offset 에 흡수된다. 그래서 속도는 t=0부터 나온다 —
//  180초 웜업도, 재영점 중 침묵도 속도와 무관하다.
//
//  ── dP_hydro: 앞 포트가 옆 포트보다 깊이 잠긴 만큼 ─────────────────────────
//  기체가 기울면 앞 포트와 옆 포트 중점의 수심이 달라진다. 그 정수압 차이는
//  속도와 무관하므로 빼야 한다. û 를 **월드 위쪽(UP)** 을 FLU 동체 프레임으로
//  표현한 것이라 하면 (theta=피치, phi=롤, 둘 다 발행값[도]):
//
//    û = ( −sin θ ,  cos θ·sin φ ,  cos θ·cos φ )          ← yaw 는 안 들어간다
//    d_front − d_mid = −(L · û) = Lx·sin θ − Ly·cos θ·sin φ − Lz·cos θ·cos φ
//    dP_hydro[mbar]  = (rho·g/100) · (d_front − d_mid)
//
//  검산: 수평이면 û=(0,0,1). 코 아래(theta>0)면 Lx·sin theta > 0 → 앞이 더 깊다 → 압력 상승. ✓
//
//  ※ 함정 1 — 피치 부호. 발행 pitch 는 **코 아래가 양수**다(항공 규약 반대).
//    항공 규약으로 머릿속 변환부터 하고 −Lx·sin θ 라고 쓰면 기준 피치 7.9도에서
//    4.7 mbar 가 어긋난다 — 1.0 m/s 동압(4.99)과 맞먹는다.
//  ※ 함정 2 — û 인가 ĝ 인가. EKF 의 g_b(= q.conjugate()*UnitZ, :1038)는 이름과 달리
//    **UP 벡터**다(정지 시 위를 가리키는 비력과 비교하므로). 그 줄을 복사하면
//    식 전체가 뒤집힌다. 여기서는 변수명을 u_up 으로 쓰고 g 라는 이름을 쓰지 않는다.
//  ※ 함정 3 — 두 정압을 역분산 가중하지 말 것. ch2 가 시끄럽다고 가중하면 유효점이
//    기하학적 중점을 벗어나 1차 롤 감도가 되살아난다. 단순 평균을 쓴다.
//  ※ Lz 는 수평에서 상수(−K·Lz)라 q_offset 이 흡수하지만, cos theta 변화 때문에
//    ±20도에서 2차 효과가 남는다. Lz=5cm 면 0.29 mbar ≈ 피치 1도. 무시하지 말 것.
//
//  ── 압력 샘플 지연 ─────────────────────────────────────────────────────────
//  압력 한 샘플은 발행 시점의 값이 아니다. i2c_driver_node 의 3상태 기계에서
//  t0 에 변환 명령 → OSR8192 는 ~17ms 에 끝남 → t0+40ms 에 수거 → t0+80ms 에 발행.
//  적분 중심이 t0+8.5ms 이므로 **압력이 대표하는 시각은 발행보다 약 72ms 과거**다.
//  2Hz 꼬리치기·피치 진폭 3도면 그동안 자세가 1.5~3도 어긋나 0.45~0.9 mbar —
//  0.8 m/s 동압의 1/4 이다. 그래서 자세를 100Hz 링버퍼에 담아 과거 값으로 보간한다.
//  ※ 세 채널이 같은 10ms 틱에서 변환을 시작하므로 앞↔옆 사이엔 지연 차가 없다(q는 안전).
//  ※ i2c_driver_node 의 IIR(현재 우회)을 되살리면 군지연 ~860ms 가 붙어 이 값이
//    통째로 무의미해진다. 되살릴 때 pressure_lag_ms 를 반드시 다시 정할 것.
//
//  ── 대기창 물속 영점 (wet-zero, 2026-09-16) ────────────────────────────────
//  0913·0914·0915 수조 로그 분석 결과: **공기 중 영점은 입수 뒤 무효다.** 젖으면 채널마다
//  영점이 다르게 흘러(0915: P0 +0.65 / P1 +0.35 / P2 −0.2 mbar) 정지 상태에서 Speed 가
//  +0.3~0.4 m/s 남고, 자세 오차가 겹치면 −0.4 m/s 도 나온다. 속도 신호 자체가 작아서
//  (0.4 m/s = 0.8 mbar, 피치 1도 = 0.30 mbar) 영점 0.3 mbar 가 곧 0.25 m/s 다.
//
//  그래서 **AUTO 진입 뒤 꼬리가 돌기 전 대기(start_delay_sec) 동안** 로봇이 조용한 구간의
//  q 를 그 주행의 영점으로 잡는다. 실행마다 새로 잡는다 — 물에서 꺼냈다 넣으면 영점이 바뀐다.
//
//    WAIT 중 매 압력 샘플:  q = q_raw − dP_hydro   (q_offset 은 안 뺀다 — 이 영점이 Δb 까지 흡수)
//                          still = |수심 변화율| < 5 mm/s  AND  |자이로| 1초 평균 < 5 dps
//    WAIT → RUN 순간:      ① still 이 연속 still_min_sec(2초) 이상인 구간 중 **가장 늦은** 것의
//                             q 중앙값 → 영점 (src 1). 늦은 것 = 가장 자리 잡은 상태
//                          ② 없으면 대기 마지막 fallback_sec(2초)의 중앙값 (src 2)
//                          ③ 그마저 min_samples(5) 미만이면 영점 0, src 0 (기존 동작과 같음)
//    이후 (RUN·그 뒤 IDLE): q_wz = q − 영점,  speed_wz = k·sign·sqrt(2|q_wz|/rho)
//
//  · 수심 변화율은 최근 1초의 **선형회귀 기울기**다. 단순 차분은 잡음이 28 mm/s 라 못 쓴다.
//    대기압 영점과 무관하게 절대압 평균의 기울기를 쓰므로 웜업 전에도 판정된다.
//  · 자이로는 /raw/imu_6dof 의 **원시 도/초**(바이어스 포함)를 그대로 쓴다 — 로그의 GX/GY/GZ
//    와 같은 값이어야 오프라인 재현이 되기 때문이다. 문턱 5 dps 는 0915 실측(정지 부유
//    6.2~6.5, 넣는 중 8~9)의 경계값이라 폴백이 잦으면 7 로 완화한다.
//  · 기존 speed/q(q_offset·LPF·데드밴드)는 **그대로 둔다**(비교용). 새 값은 필터 없이 샘플
//    그대로 낸다 — 사후 분석이 같은 식을 오프라인으로 돌려 대조하기 위해서다.
//  · 주기적 재영점은 하지 않는다 — 헤엄치는 중 동압이 영점에 흡수된다.
//  · 조종기 링크가 물속에서 끊겨 버튼을 누른 뒤 손으로 넣는 구조라 버튼 직후 4~5초는
//    가라앉는 중(수심 +14~21 mm/s)이다. 대기 5초면 폴백이 잦을 수 있다 — start_delay_sec
//    10 이 권장값이다 (auto_scenario_node 파라미터).
//  · 문턱은 wet_zero_* 파라미터로 **재시작 없이** 바꿀 수 있고, WAIT 진입 순간에 잠긴다.
//  · WAIT 진입 때 이전 영점은 지운다(NaN). 즉 한 행의 영점은 언제나 "그 행이 속한 주행"의 것이다.
//    대기가 주행 없이 끝나면(MANUAL 로 나감) 버린다 — 적용할 주행이 없다.
//
//  ── /filtered/hydro 배열 규격 (15) ─────────────────────────────────────────
//    [0] depth        [m]     수심. 영점 미포착·정압 전멸이면 NaN
//    [1] speed        [m/s]   부호 있음. 앞 포트 사망·자세 없음이면 NaN
//    [2] q            [mbar]  보정·영점 후, 저역통과·데드밴드 적용
//    [3] q_raw        [mbar]  **보정 전 순수 차압** (오프라인 재계산용)
//    [4] dP_hydro     [mbar]  자세 보정으로 뺀 양
//    [5] static_gauge [mbar]  살아있는 정압 포트의 게이지압 평균
//    [6] pitch_used   [도]    **실제로 보간해 쓴 피치** (5~7열 스냅샷과 다르다)
//    [7] flags        비트    아래 FLAG_* 참조
//   ── 대기창 물속 영점 (2026-09-16 추가, 위 절 참조) ──
//    [8]  wz_zero     [mbar]  이번 주행에 적용 중인 대기창 영점. 확정 전엔 NaN, "없음"으로 확정되면 0
//    [9]  wz_src      0 없음 / 1 정지 구간 / 2 대기 끝 폴백
//    [10] wz_t0_age   [s]     영점 구간 시작이 지금보다 얼마나 과거인가 (로거가 Time(s) 축으로 환산)
//    [11] wz_t1_age   [s]     영점 구간 끝. float32 에 epoch 초를 실으면 128초 단위로 뭉개져 나이로 보낸다
//    [12] wz_still    0/1     WAIT 중 이번 샘플의 정지 판정. WAIT 밖에서는 0
//    [13] q_wz        [mbar]  (q_raw − dP_hydro) − wz_zero. **필터·데드밴드 없음**, 샘플 그대로
//    [14] speed_wz    [m/s]   k·sign(q_wz)·sqrt(2|q_wz|/rho). 영점 확정 전엔 NaN
//  커스텀 메시지를 만들지 않는 프로젝트 관례를 따른다. flags를 float에 싣는 것도
//  /filtered/ekf_status data[10] 과 같은 방식이다 (float32는 2^24까지 정수 정확).
// =============================================================================

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>
#include <std_msgs/msg/int32.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <algorithm>
#include <cmath>
#include <chrono>
#include <cstdlib>
#include <cstdio>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <deque>
#include <vector>

// 압력 토픽의 실효 주기 [Hz]. i2c_driver_node 의 상태 머신이 정하는 값이고, 여기서는
// LPF 계수·데드밴드 문턱·수집 시간 안내에 쓴다. **드라이버를 바꾸면 여기도 바꿔야 한다** —
// 2026-09-19 에 온도를 10사이클에 한 번만 읽도록 바꾸면서 11 -> 약 19.3Hz 가 됐다.
// 틀리면 조용히 어긋난다: dt 가 틀리면 LPF 시상수가, 이 값이 틀리면 데드밴드 문턱이 밀린다.
static constexpr double PRESS_HZ = 19.3;

// 배열 인덱스 — 숫자를 코드 여기저기 흩뿌리지 않는다
enum { H_DEPTH = 0, H_SPEED, H_Q, H_QRAW, H_DPHYDRO, H_STATIC, H_PITCH, H_FLAGS,
       // 대기창 물속 영점 (2026-09-16). 기존 8칸 뒤에 덧붙인다 — 열 번호로 읽는 소비자가 안 깨지게
       H_WZ_ZERO, H_WZ_SRC, H_WZ_T0_AGE, H_WZ_T1_AGE, H_WZ_STILL, H_WZ_Q, H_WZ_SPEED,
       H_LEN };

// /auto/state 값. auto_scenario_node 가 정의하고 data_logger_node 도 같은 숫자로 읽는다 —
// 바꾸면 세 파일을 같이 바꿔야 한다 (±5000 모드 규약과 같은 종류의 약속).
enum { AUTO_STATE_IDLE = 0, AUTO_STATE_WAIT = 1, AUTO_STATE_RUN = 2 };

// 플래그. 앞쪽(0x001~0x020)은 "정상 동작 중"을 켜는 비트, 뒤쪽은 고장 비트다.
static constexpr uint32_t FLAG_DEPTH_OK   = 0x001;   // 수심 유효
static constexpr uint32_t FLAG_SPEED_OK   = 0x002;   // 속도/q 유효
// 정상값: 육상 대기 0x015 (수심+대기영점+자세), 물속 주행 0x01F (+속도+q영점)
// 0x1000 이 켜지면 지연 보정이 꺼진 것과 같다 — 정상 동작에서는 절대 안 뜬다
static constexpr uint32_t FLAG_ATM_ZERO   = 0x004;   // 대기압 영점 확보
static constexpr uint32_t FLAG_Q_ZERO     = 0x008;   // 물속 q 영점 확보
static constexpr uint32_t FLAG_ATT_FRESH  = 0x010;   // 자세 신선 (지연 보간 성공)
static constexpr uint32_t FLAG_ATT_MISSING = 0x020;  // 자세 없음 -> **속도를 내지 않는다**(NaN)
static constexpr uint32_t FLAG_FRONT_DEAD = 0x040;   // 앞(정체압) 포트 사망
static constexpr uint32_t FLAG_LEFT_DEAD  = 0x080;   // 좌 정압 포트 사망
static constexpr uint32_t FLAG_RIGHT_DEAD = 0x100;   // 우 정압 포트 사망
static constexpr uint32_t FLAG_Q_DEADBAND = 0x200;   // q 데드밴드 내 -> 속도 0 으로 보고
static constexpr uint32_t FLAG_Q_NEGATIVE = 0x400;   // q<-3sigma 지속: 배정 뒤바뀜/기포/막힘 의심
static constexpr uint32_t FLAG_PRESS_STOP = 0x800;   // 압력 스트림 정지
static constexpr uint32_t FLAG_ATT_STALE  = 0x1000;  // 자세가 지연(72ms)보다 낡아 보간 못 함
// 2026-12-04: 대기압 영점이 **이번 세션에서 잡은 값이 아니라 파일에서 읽은 값**이다. 날씨가 달라
// 수심이 수 cm 틀릴 수 있는데(12-01 기동: 공기 중 185초 동안 +0.085 m) FLAG_ATM_ZERO 만으로는
// 확정값과 구별이 안 됐다. 웜업 뒤 재포착에 성공하면 꺼진다. 재포착을 포기해도 켜진 채 남는다.
static constexpr uint32_t FLAG_ATM_PROVISIONAL = 0x2000;

class HydroEstimatorNode : public rclcpp::Node {
public:
    // 노드 시계 = 단조 시계 (2026-12-04). 이 노드의 경과 시간(웜업 180초, 대기창, 압력·자세 나이,
    // 영점 구간 나이)을 벽시계로 재면 NTP 가 시계를 건너뛸 때 전부 틀어진다 — 웜업이 즉시 끝나고,
    // WAIT 중이면 /auto/state "끊김"으로 대기창이 리셋된다 (pid_control_node 머리 주석 참조).
    // **영점 파일의 epoch 만은 벽시계여야 한다**(세션을 넘어 나이를 재므로) — wall_seconds() 를 쓴다.
    HydroEstimatorNode() : Node("hydro_estimator_node", rclcpp::NodeOptions().clock_type(RCL_STEADY_TIME)) {
        declare_params();
        load_port_map();

        node_start_time_ = this->now();
        last_press_time_ = this->now();
        // 기본 생성된 rclcpp::Time 은 시계 종류가 달라 this->now() 와 빼면 예외가 난다.
        // 디스크에서 영점을 적재하면 압력이 오기 전에 btn1 판정에 닿을 수 있다.
        last_static_gauge_time_ = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());
        last_att_time_   = this->now() - rclcpp::Duration::from_seconds(3600.0);   // "아직 없음"
        q_collect_start_ = this->now();
        last_auto_state_time_ = this->now();
        wz_t0_ = wz_t1_ = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());

        for (int i = 0; i < 3; i++) atm_offset_[i] = NAN;

        // 저장된 영점이 신선하면 그대로 쓴다 — respawn 되어도 수심이 안 끊긴다.
        load_zero_file();

        pressure_sub_ = this->create_subscription<std_msgs::msg::Float32MultiArray>(
            "/sensor/pressure_raw", 10,
            std::bind(&HydroEstimatorNode::pressure_callback, this, std::placeholders::_1));

        hydro_pub_ = this->create_publisher<std_msgs::msg::Float32MultiArray>("/filtered/hydro", 10);

        // 구 state_estimation_ekf_node 에서 이관. 규격(3열, 게이지 mbar, 죽은 채널 NaN)
        // 을 그대로 유지하므로 data_logger_node 는 바뀐 것을 모른다.
        pressure_cal_pub_ = this->create_publisher<std_msgs::msg::Float32MultiArray>(
            "/sensor/pressure_calibrated", 10);

        // btn1 롱프레스(정확히 3초) = 대기압 재영점(공기 중 전용). EKF에서 이관했다 —
        // 버튼을 해석하는 곳이 늘어난 게 아니라 옮겨간 것이다.
        rc_status_sub_ = this->create_subscription<std_msgs::msg::Int32MultiArray>(
            "/rc/status", 10,
            std::bind(&HydroEstimatorNode::rc_status_callback, this, std::placeholders::_1));

        // 자세는 **순수값** 토픽을 쓴다 — /filtered/attitude 는 AUTO 모드에서 roll 에
        // +5000 이 실리고 yaw 에 btn2 오프셋이 적용된다. 여기서 필요한 건 물리량이다.
        attitude_sub_ = this->create_subscription<geometry_msgs::msg::Vector3>(
            "/filtered/attitude_ekf", 50,
            std::bind(&HydroEstimatorNode::attitude_callback, this, std::placeholders::_1));

        // 포트 배정 뒤바뀜 감시용. 꼬리가 도는데 q 가 계속 음수면 앞/옆이 바뀐 것이다.
        rpm_sub_ = this->create_subscription<std_msgs::msg::Int32>(
            "/sensor/tail_rpm", 10,
            std::bind(&HydroEstimatorNode::rpm_callback, this, std::placeholders::_1));

        // 대기창 정지 판정 입력 — 자이로 크기 이력 (100 Hz)
        imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
            "/raw/imu_6dof", 50,
            std::bind(&HydroEstimatorNode::imu_callback, this, std::placeholders::_1));

        // AUTO 대기/주행 상태 (auto_scenario_node, 100 Hz). WAIT 에 들어가면 수집, RUN 으로
        // 넘어가면 확정. 모드(±5000)만으로는 "대기가 끝난 순간"을 알 수 없어 따로 받는다.
        auto_state_sub_ = this->create_subscription<std_msgs::msg::Int32>(
            "/auto/state", 10,
            std::bind(&HydroEstimatorNode::auto_state_callback, this, std::placeholders::_1));

        zero_q_srv_ = this->create_service<std_srvs::srv::Trigger>(
            "/hydro/zero_q",
            std::bind(&HydroEstimatorNode::handle_zero_q, this,
                      std::placeholders::_1, std::placeholders::_2));

        zero_atm_srv_ = this->create_service<std_srvs::srv::Trigger>(
            "/hydro/zero_atm",
            std::bind(&HydroEstimatorNode::handle_zero_atm, this,
                      std::placeholders::_1, std::placeholders::_2));

        // 압력이 끊긴 것을 알리는 워치독. 압력 콜백 안에서만 판정하면 스트림이
        // 아예 멈췄을 때 판정 자체가 안 돌아 영원히 침묵한다.
        watchdog_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(500), std::bind(&HydroEstimatorNode::watchdog, this));

        // wet_zero_* 만 재시작 없이 바꿀 수 있다 (WAIT 진입 순간에 잠긴다). 다른 파라미터는
        // 콜백이 없던 때와 같이 "성공"만 뜨고 먹히지 않는다 — docs/operation.md 7.2.
        param_cb_ = this->add_on_set_parameters_callback(
            [this](const std::vector<rclcpp::Parameter> &ps) {
                rcl_interfaces::msg::SetParametersResult r;
                r.successful = true;
                for (const auto &p : ps) {
                    const auto &n = p.get_name();
                    if (n.rfind("wet_zero_", 0) != 0) continue;
                    if (n == "wet_zero_enable") {
                        wz_enable_ = p.as_bool();
                    } else if (n == "wet_zero_min_samples") {
                        if (p.as_int() < 1) {
                            r.successful = false; r.reason = n + " 은 1 이상이어야 합니다";
                            RCLCPP_ERROR(this->get_logger(), "[Hydro] %s", r.reason.c_str());
                            break;
                        }
                        wz_min_samples_ = static_cast<int>(p.as_int());
                    } else {
                        const double v = p.as_double();
                        const double lo = (n == "wet_zero_window_sec") ? 0.2 : 0.0;
                        if (!(v >= lo)) {   // NaN 도 여기서 걸린다
                            r.successful = false;
                            r.reason = n + " 은 " + std::to_string(lo) + " 이상이어야 합니다";
                            RCLCPP_ERROR(this->get_logger(), "[Hydro] %s", r.reason.c_str());
                            break;
                        }
                        if      (n == "wet_zero_min_gauge_mbar")        wz_min_gauge_     = v;
                        else if (n == "wet_zero_still_depth_rate_mm_s") wz_rate_max_      = v;
                        else if (n == "wet_zero_still_gyro_dps")        wz_gyro_max_      = v;
                        else if (n == "wet_zero_still_min_sec")         wz_still_min_sec_ = v;
                        else if (n == "wet_zero_fallback_sec")          wz_fallback_sec_  = v;
                        else if (n == "wet_zero_window_sec")            wz_window_sec_    = v;
                        else continue;
                    }
                    RCLCPP_WARN(this->get_logger(),
                        "[Hydro] %s 변경 -> 대기창 영점: %s, 정지 기준 수심변화 < %.1f mm/s & 자이로 < %.1f dps "
                        "& 게이지 >= %.1f mbar (창 %.1f초), 연속 %.1f초, 폴백 %.1f초, 최소 %d샘플"
                        "  (**다음 AUTO 진입부터 적용**)",
                        n.c_str(), wz_enable_ ? "켜짐" : "꺼짐", wz_rate_max_, wz_gyro_max_,
                        wz_min_gauge_, wz_window_sec_,
                        wz_still_min_sec_, wz_fallback_sec_, wz_min_samples_);
                }
                return r;
            });

        log_effective_params();
    }

private:
    // =========================================================================
    //  파라미터
    // =========================================================================
    void declare_params() {
        rho_        = this->declare_parameter<double>("water_density", 997.0);   // kg/m^3 담수 25도. 해수 1025
        gravity_    = this->declare_parameter<double>("gravity", 9.80665);
        // 압력[mbar] -> 수심[m] 환산 계수. rho*g/100. 담수에서 97.77 mbar/m,
        // 즉 1 mbar = 10.23 mm. 이 한 줄이 이 노드의 존재 이유다.
        mbar_per_m_ = rho_ * gravity_ / 100.0;   // = K_. 수심 경로에서 쓰는 이름

        // [N2] 대기압 영점 캡처 전 웜업 대기(초). 구 EKF의 PRESSURE_WARMUP_SEC
        // 이 여기로 왔다 — 근거도 함께 옮긴다.
        //
        // 300초였다 -> 180초 (2026-08-20). 300초는 30BA 시절 "ch0 초반 250초
        // 급강하"를 넘기려고 정한 값인데, 02BA로 교체한 뒤 실측하니 **그 급강하
        // 자체가 없었다**:
        //   - 25분 기록에서 t=30초 시점부터 기울기가 이미 ±0.05mbar/분 이내
        //     (기울기 추정의 잡음 하한 ±0.019와 같은 급)
        //   - 25분 총 이동량 ch0 -0.08 / ch1 -0.41 / ch2 -0.11 mbar (0.8~4.2mm)
        //   - 평가 구간을 고정해 캡처 시각만 바꿔보면 180초와 300초의 수심 오차
        //     차이가 0.03~0.17mm 로, 센서 잡음(0.16mm)과 구분되지 않는다
        // ch1만 25분 내내 꾸준히 흐르는데, 이건 잦아드는 전이가 아니라서 웜업을
        // 늘려도 해결되지 않는다(재영점이나 센서 교체로 다뤄야 할 문제다).
        //
        // ※ 이 측정은 **최종 조립 전** 상태였다. 하우징이 닫히면 열·기밀 조건이
        //   달라져 급강하가 되살아날 수 있으므로, 최종 조립 후 press_char.py 로
        //   재확인할 것. 180초는 그때까지의 안전 마진을 겸한다 (실측상 0초여도
        //   ch0/ch2는 차이가 없었다).
        //
        // ※ 이 기다림이 늦추는 것은 **수심뿐**이다. 속도(피토 차압)는 영점이
        //   필요 없어 t=0부터 나온다 — 채널별 대기압 오프셋이 차압에 상수로만
        //   들어가고 그건 물속 q 영점에 흡수되기 때문이다.
        warmup_sec_ = this->declare_parameter<double>("atm_warmup_sec", 180.0);

        // 하한 10: 1 이하에 죽은 채널이 겹치면 stat_of(빈 벡터)가 범위 밖을 읽었고, 음수면
        // reserve() 가 예외를 던져 respawn 루프에 빠졌다 (2026-12-04).
        atm_window_     = std::max(10, static_cast<int>(this->declare_parameter<int>("atm_window_samples", 101)));
        atm_spread_max_ = this->declare_parameter<double>("atm_spread_max_mbar", 1.5);
        // 자동 포착의 물속 가드 (2026-12-04, collect_atm). 정압이 기동 후 최솟값보다 이만큼 [mbar]
        // 올라와 있으면 "기동 뒤 입수"로 보고 포착을 미룬다. 3 mbar = 약 3 cm. 0 이하 = 끔.
        atm_wet_rise_mbar_ = this->declare_parameter<double>("atm_wet_rise_mbar", 3.0);
        atm_min_mbar_   = this->declare_parameter<double>("atm_valid_min_mbar", 900.0);
        atm_max_mbar_   = this->declare_parameter<double>("atm_valid_max_mbar", 1100.0);

        // 두 영점의 유효기간은 **다르다**. 같은 파일에 저장하지만 성질이 반대다.
        //
        // 대기압 영점은 절대압이라 날씨를 그대로 맞는다. 3.87일 벤치 실측:
        //   1시간 최악 1.50 / 8시간 최악 3.42 / 하루 최악 3.02 mbar (= 수심 3.5 cm)
        // 그래서 오래된 값을 그대로 쓰면 안 된다. 다만 **버리는 대신 잠정값으로 쓰고
        // 웜업 뒤 다시 잡아 교체한다** — 그러면 기동 직후 수심이 NaN 인 구간이 없어지고
        // 정확도도 잃지 않는다. 유효기간은 "잠정값으로 쓸 만한가"의 의미다.
        atm_zero_max_age_ = this->declare_parameter<double>("atm_zero_max_age_sec", 86400.0);
        //
        // q 영점은 **차압**이라 날씨가 세 채널에 똑같이 걸려 지워진다. 같은 3.87일
        // 기록에서 차압의 블록평균 표준편차가 10분~6시간 내내 0.053 mbar 로 **평평했다**
        // (다시 커지지 않았다 = random walk 없음). 즉 하루를 가도 0.053 mbar 이내이고
        // 그건 1.0 m/s 에서 0.53 % 다. 그리고 재포착에 물속 정지가 필요해 자동으로 못 한다.
        q_zero_max_age_   = this->declare_parameter<double>("q_zero_max_age_sec", 86400.0);

        press_timeout_  = this->declare_parameter<double>("pressure_timeout_sec", 0.5);

        // ---- 속도(피토) ----
        // 기하는 **실측에서 역산한 값을 넣는다.** 자로 잰 값이 아니라 물속 틸트
        // 시험에서 q_raw 를 sin(theta) 에 회귀해 얻은 기울기다. 실효 압력탭 위치는
        // 국소 유동 때문에 기하학적 위치와 다르다.
        //   기울기 = K·Lx,  절편 = q_offset  (K = rho·g/100 = 97.77 mbar/m)
        // 초기값 0.176 m 는 설계 치수(앞 포트 ~ 옆 포트 중점 앞뒤 거리)다.
        lever_x_    = this->declare_parameter<double>("lever_x_m", 0.176);
        lever_y_    = this->declare_parameter<double>("lever_y_m", 0.0);
        lever_z_    = this->declare_parameter<double>("lever_z_m", 0.0);

        // k = 1/sqrt(Cp_front − Cp_static). 옆구리 플러시 포트는 동체 주위 가속 때문에
        // 자유류 정압보다 낮게 읽으므로(Cp<0) 차압이 부풀려진다. k 가 그걸 흡수한다.
        // 기본값 0.7255 = 1/sqrt(1.9) — 견인 시험 분석의 환산식 sqrt(200|D|/(997·1.9))
        // 에서 온 값 (2026-11-04, docs/speed_fusion.md §1.4). 그 분석은 꼬리치기 옆미끄러짐을
        // **요 각속도 Ω² 항으로 따로 보정**하므로 예인 k 가 성립한다. 이 노드의 speed_wz 에는
        // Ω² 항이 없어서 꼬리치기 중엔 여전히 낮게(심하면 음수로) 읽는다 — 보정된 값은
        // speed_fusion_node 의 출력을 볼 것. 예인 k 를 Ω² 항 없이 자력 주행에 맞추려 들지 말 것.
        speed_k_    = this->declare_parameter<double>("speed_k", 1.0 / std::sqrt(1.9));

        pressure_lag_ms_ = this->declare_parameter<double>("pressure_lag_ms", 72.0);
        att_timeout_ms_  = this->declare_parameter<double>("attitude_timeout_ms", 300.0);

        // **q 를 먼저 필터링하고 그 다음에 제곱근**을 취한다. 반대로 하면 부호 채터를
        // 데드밴드로 정리할 수 없고 Jensen 부등식으로 저속에서 편향이 생긴다.
        // tau 는 꼬리치기 주기의 2배 이상이어야 한다 — 좌우 평균이 못 잡는 O(beta^2)
        // 성분이 박자 주파수로 남기 때문이다. 1~3Hz 면 1.0초가 2~3주기를 덮는다.
        q_lpf_tau_   = this->declare_parameter<double>("q_lpf_tau_sec", 1.0);
        q_sigma_     = this->declare_parameter<double>("q_sigma_mbar", 0.189);   // 실측 샘플당
        q_deadband_n_= this->declare_parameter<double>("q_deadband_sigma", 3.0);
        q_offset_max_= this->declare_parameter<double>("q_offset_max_mbar", 10.0);
        q_window_    = std::max(5, static_cast<int>(this->declare_parameter<int>("q_zero_window_samples", 58))); // ~3초 @19.3Hz (11Hz 시절 33)
        q_spread_max_= this->declare_parameter<double>("q_zero_spread_max_mbar", 0.5);
        min_submerged_ = this->declare_parameter<double>("min_submerged_mbar", 3.0);
        // 58샘플이 19.3Hz 면 3초. 30초를 주면 절반이 유실돼도 끝난다.
        q_collect_timeout_ = this->declare_parameter<double>("q_zero_timeout_sec", 30.0);

        // ---- 대기창 물속 영점 (2026-09-16) — 근거는 파일 머리말 ----
        // 수치는 0915 수조 로그에서 정했다. 정지 1.5 / 가라앉는 중 14~21 mm/s, 자이로는
        // 정지 부유 6.2~6.5 / 넣는 중 8~9 dps 의 경계값. 2초는 잡음 σ 0.15 mbar 에서
        // 22샘플 중앙값이 ±0.05 mbar 가 되는 길이다.
        wz_enable_        = this->declare_parameter<bool>("wet_zero_enable", true);
        wz_rate_max_      = this->declare_parameter<double>("wet_zero_still_depth_rate_mm_s", 5.0);
        // 7.0 으로 완화 (2026-10-29). 5.0 은 실측 로그 100개 WAIT 창에서 src=1(정지 구간)
        // 비율이 43% 뿐이고 나머지는 폴백(src=2)으로 떨어졌다 — 정지로 판정된 샘플의 자이로가
        // 4.0~4.9 dps 로 문턱에 거의 붙어 있었기 때문이다. 설계 당시 근거였던 0915 실측도
        // "정지 부유 6.2~6.5 dps" 였으니 문턱 5 는 처음부터 측정값보다 낮았다.
        // 7.0 으로 올리면 src=1 이 68% 로 오르고, **기존에 src=1 이던 창의 영점은 평균
        // 0.010 mbar 만 움직인다**(센서 잡음 0.19 의 1/20) — 잘 잡히던 것을 망치지 않는다.
        // 바이어스 포함 원시 자이로를 쓰므로(오프라인 재현용) 세션별 바이어스가 크기에
        // 그대로 더해지는 것도 감안한 값이다. 8.0 은 +4% 뿐이고 들어올림 구간(8~10 dps)에
        // 가까워져 택하지 않았다.
        wz_gyro_max_      = this->declare_parameter<double>("wet_zero_still_gyro_dps", 7.0);
        wz_still_min_sec_ = this->declare_parameter<double>("wet_zero_still_min_sec", 2.0);
        wz_fallback_sec_  = this->declare_parameter<double>("wet_zero_fallback_sec", 2.0);
        wz_min_samples_   = this->declare_parameter<int>("wet_zero_min_samples", 5);
        wz_window_sec_    = this->declare_parameter<double>("wet_zero_window_sec", 1.0);   // 변화율·자이로 평균 창
        // 정지 판정에 "물속인가"를 더한다 (2026-10-29). 10-24 로그에서 대기 중 로봇을 손으로
        // **들어올렸다 다시 넣은** 창이 있었고, 입수 **전** 공기 중 구간(자이로 5.3~6.3,
        // 수심 변화 ~0)이 정지로 판정돼 공기 중 q 가 영점이 될 수 있었다 — 물속 값과
        // 2.46 mbar 차이(= 0.7 m/s 급)다. 조종기가 물속에서 끊겨 버튼을 누른 뒤 손으로
        // 넣는 운용이라 "대기 중엔 이미 물속"을 가정할 수 없다. collect_q_zero 가 쓰는
        // min_submerged_mbar(3.0) 와 같은 기준이되, 대기 영점은 더 보수적으로 가도 되므로
        // 따로 둔다. 0 이하로 두면 이 검사를 끈다.
        wz_min_gauge_     = this->declare_parameter<double>("wet_zero_min_gauge_mbar", 3.0);

        K_ = rho_ * gravity_ / 100.0;

        const char *home = getenv("HOME");
        // **config/ 다. log_csv/ 가 아니다.** log_csv/ 는 지워도 되는 로그가 쌓이는 곳이라
        // 정리 한 번에 영점·배정이 같이 날아간다 — 2026-08-25 에 지자기 보정 파일이
        // 그렇게 사라져 EKF 가 기본값으로 돌고 있었다(docs/imu_detailed.md §10.1).
        const std::string base = home ? (std::string(home) + "/ros2_ws/config/") : "./config/";
        port_map_path_ = this->declare_parameter<std::string>("port_map_path", base + "port_map.txt");
        zero_path_     = this->declare_parameter<std::string>("zero_file_path", base + "hydro_zero.txt");
    }

    void log_effective_params() {
        RCLCPP_INFO(this->get_logger(), "=========================================");
        RCLCPP_INFO(this->get_logger(), "[Hydro] 수심/속도 추정 노드 기동");
        RCLCPP_INFO(this->get_logger(), "[Hydro]   포트 배정: 정체압=ch%d, 정압좌=ch%d, 정압우=ch%d  (%s)",
                    ch_front_, ch_left_, ch_right_, port_map_note_.c_str());
        RCLCPP_INFO(this->get_logger(), "[Hydro]   rho=%.1f kg/m^3, g=%.5f -> %.2f mbar/m (1 mbar = %.2f mm)",
                    rho_, gravity_, mbar_per_m_, 1000.0 / mbar_per_m_);
        RCLCPP_INFO(this->get_logger(), "[Hydro]   대기압 영점: 웜업 %.0f초, 창 %d샘플(중앙값), 산포한계 %.2f mbar, 타당범위 [%.0f, %.0f]",
                    warmup_sec_, atm_window_, atm_spread_max_, atm_min_mbar_, atm_max_mbar_);
        if (atm_captured_) {
            RCLCPP_INFO(this->get_logger(), "[Hydro]   대기압 영점: %.3f / %.3f / %.3f mbar%s",
                        atm_offset_[0], atm_offset_[1], atm_offset_[2],
                        atm_provisional_ ? "  (**잠정** — 웜업 뒤 교체 예정)" : "");
        }
        RCLCPP_INFO(this->get_logger(), "[Hydro]   영점 유효기간: 대기압 %.0f시간(잠정 적재용), q %.0f시간",
                    atm_zero_max_age_ / 3600.0, q_zero_max_age_ / 3600.0);
        RCLCPP_INFO(this->get_logger(), "[Hydro] 출력: /filtered/hydro [depth, speed, q, q_raw, dP_hydro, static, pitch, flags,"
                                        " wz_zero, wz_src, wz_t0_age, wz_t1_age, wz_still, q_wz, speed_wz]");
        RCLCPP_INFO(this->get_logger(),
                    "[Hydro] 대기창 물속 영점: %s — AUTO 대기(/auto/state=1) 중 정지 구간(수심변화 < %.1f mm/s & "
                    "자이로 < %.1f dps & 게이지 >= %.1f mbar, 연속 %.1f초)의 q 중앙값. "
                    "없으면 마지막 %.1f초 폴백, %d샘플 미만이면 영점 없음",
                    wz_enable_ ? "켜짐" : "**꺼짐**", wz_rate_max_, wz_gyro_max_, wz_min_gauge_,
                    wz_still_min_sec_, wz_fallback_sec_, wz_min_samples_);
        RCLCPP_INFO(this->get_logger(), "[Hydro]       /sensor/pressure_calibrated (EKF에서 이관 — 발행자는 반드시 1개)");
        RCLCPP_INFO(this->get_logger(), "[Hydro] 재영점: btn1 롱프레스 3초(공기 중에서만), 또는 서비스 /hydro/zero_atm");
        RCLCPP_INFO(this->get_logger(), "[Hydro] q 영점: %s  (물속 재포착: /hydro/zero_q)",
                    !q_zero_captured_ ? "**미확보** — 대기압 영점 포착 때 공기 Δb 로 자동으로 채웁니다"
                                      : (q_zero_from_air_ ? "공기 Δb (물속에서 다시 잡으면 더 정확)" : "물속 실측"));
        RCLCPP_INFO(this->get_logger(),
                    "[Hydro]   기하: lever=(%.3f, %.3f, %.3f) m, k=%.3f, 지연 %.0f ms",
                    lever_x_, lever_y_, lever_z_, speed_k_, pressure_lag_ms_);
        if (std::abs(speed_k_ - 1.0) < 1e-9)
            RCLCPP_WARN(this->get_logger(),
                "[Hydro] ※ speed_k=1.0 — **속도가 보정되지 않았습니다.** 자력 주행 실측으로 맞출 것 "
                "(예인으로 맞추면 안 됨: 예인은 옆미끄러짐 0이라 정체압이 온전하다).");

        // 부호 자가검증 — 함정 1(피치 부호)과 함정 2(u_up vs g)를 매 부팅마다 잡는다.
        // 코를 아래로 기울이면 앞 포트가 더 깊이 잠기므로 **양수**가 나와야 한다.
        // 10도는 물리 상수가 아니라 **자체 시험용 각도**다. 로봇의 실제 자세와 무관하다.
        {
            const double TEST_DEG = 10.0;
            const double d = dP_hydro_of(0.0, TEST_DEG);
            RCLCPP_INFO(this->get_logger(),
                "[Hydro] 부호 검증: pitch=+%.0f도(기수 아래), roll=0 -> dP_hydro=%+.3f mbar "
                "(앞 포트가 더 깊음 -> 더 높은 압력)", TEST_DEG, d);
            if (d <= 0.0)
                RCLCPP_ERROR(this->get_logger(),
                    "[Hydro] ** 부호가 음수입니다 — 축/부호 오류. 이 상태의 속도는 신뢰할 수 없습니다. **");
        }
        RCLCPP_INFO(this->get_logger(), "=========================================");
    }

    // =========================================================================
    //  포트 배정 파일 — 역할(front/left/right) <-> 먹스 채널
    // =========================================================================
    // 배열 위치가 곧 채널 신원이고(메시지에 식별 정보가 없다), 어느 커넥터의
    // 튜브가 노즈로 가느냐는 소프트웨어가 알 방법이 없다. 그래서 역할을 코드에
    // 박지 않고 파일로 뺀다 — 재배선이 코드 변경을 부르지 않게.
    // 센서 지문(PROM) 대조는 i2c_driver_node 가 한다 (거기가 PROM을 읽는 곳).
    void load_port_map() {
        ch_front_ = 0; ch_left_ = 1; ch_right_ = 2;     // 파일이 없을 때의 기본값
        port_map_note_ = "기본값";

        std::ifstream f(port_map_path_);
        if (!f.is_open()) {
            RCLCPP_WARN(this->get_logger(),
                        "[Hydro] 포트 배정 파일 없음 -> 기본값 front=ch0/left=ch1/right=ch2 (%s)",
                        port_map_path_.c_str());
            return;
        }
        bool verified = false;
        std::string line;
        while (std::getline(f, line)) {
            // **"verified:" 뒤의 첫 토큰만 본다.** 줄 안에 "yes" 가 있는지로 판정하면
            // 안내문("... 후 yes 로 바꾸십시오")이 자기 자신을 통과시킨다 — 실제로
            // verified: no 인 파일을 "물리확인 완료"로 보고하고 있었다(2026-08-25).
            const size_t vp = line.find("verified:");
            if (vp != std::string::npos) {
                std::istringstream vs(line.substr(vp + 9));
                std::string tok;
                if (vs >> tok) verified = (tok == "yes");
            }
            if (line.empty() || line[0] == '#') continue;
            std::istringstream ss(line);
            std::string role; int ch = -1;
            if (!(ss >> role >> ch)) continue;
            if (ch < 0 || ch > 2) continue;
            if      (role == "front") ch_front_ = ch;
            else if (role == "left")  ch_left_  = ch;
            else if (role == "right") ch_right_ = ch;
        }
        f.close();
        port_map_note_ = verified ? "파일, 물리확인 완료" : "파일, **물리확인 안 됨**";
        if (!verified) {
            RCLCPP_WARN(this->get_logger(),
                        "[Hydro] 포트 배정이 물리적으로 확인되지 않았습니다. 포트를 하나씩 눌러 "
                        "배열 원소가 맞는지 본 뒤 %s 의 'verified: no' 를 yes 로 바꾸십시오.",
                        port_map_path_.c_str());
        }
    }

    // =========================================================================
    //  영점 파일 — respawn 생존용
    // =========================================================================
    // launch 의 모든 노드가 respawn=True 다. 잠수 중 이 노드가 죽으면 영점이
    // 사라진 채 되살아나고, 수심이 통째로 틀어지는데 **아무 표시가 없다**.
    bool load_zero_file() {
        std::ifstream f(zero_path_);
        if (!f.is_open()) return false;
        std::string line;
        double epoch = 0.0; float o[3] = {NAN, NAN, NAN};
        double q_off = 0.0; int q_ok = 0, q_air = 0;
        bool got = false;
        while (std::getline(f, line)) {
            if (line.empty() || line[0] == '#') continue;
            std::istringstream ss(line);
            // 토큰을 문자열로 받아 strtod/strtof 로 푼다 (2026-12-04). 포착 때 죽어 있던 채널의
            // 영점은 NaN 이라 "nan" 으로 저장되는데, libstdc++ 의 `>> float` 는 "nan" 을 못 읽는다 —
            // 그래서 채널 하나만 죽어 있었어도 **파일 전체가 로그 한 줄 없이 버려졌다.**
            std::string tk[4];
            if (ss >> tk[0] >> tk[1] >> tk[2] >> tk[3]) {
                char *end = nullptr;
                epoch = std::strtod(tk[0].c_str(), &end);
                bool parsed = (end != tk[0].c_str());
                for (int i = 0; i < 3 && parsed; i++) {
                    o[i] = std::strtof(tk[i + 1].c_str(), &end);
                    parsed = (end != tk[i + 1].c_str());
                }
                if (parsed) {
                    got = true;
                    ss >> q_off >> q_ok >> q_air;   // 옛 형식이면 못 읽은 칸은 0 으로 남는다
                    break;
                }
            }
        }
        f.close();
        if (!got) {
            RCLCPP_WARN(this->get_logger(), "[Hydro] 영점 파일을 해석하지 못했습니다 (%s) -> 영점 없이 시작합니다.",
                        zero_path_.c_str());
            return false;
        }

        const double age = wall_seconds() - epoch;
        zero_file_age_ = age;
        if (age < 0.0) {
            RCLCPP_WARN(this->get_logger(), "[Hydro] 저장된 영점의 시각이 미래입니다 (%.0f초) -> 무시합니다.", age);
            return false;
        }

        // ── 대기압: 잠정 적재. 웜업 뒤 다시 잡아 교체한다 ──
        const bool any_finite = std::isfinite(o[0]) || std::isfinite(o[1]) || std::isfinite(o[2]);
        if (!any_finite) {
            RCLCPP_WARN(this->get_logger(), "[Hydro] 저장된 대기압 영점이 세 채널 모두 NaN 입니다 -> 쓰지 않습니다.");
        } else if (age <= atm_zero_max_age_) {
            for (int i = 0; i < 3; i++) atm_offset_[i] = o[i];
            atm_captured_    = true;
            atm_provisional_ = true;     // 아직 이번 세션에서 잡은 값이 아니다
            atm_from_file_   = true;     // FLAG_ATM_PROVISIONAL — 이번 세션 포착에 성공해야 꺼진다
            RCLCPP_WARN(this->get_logger(),
                "[Hydro] 대기압 영점을 **잠정값으로** 적재 (%.0f시간 전): %.3f / %.3f / %.3f mbar. "
                "웜업 뒤 다시 잡아 교체합니다 — 그때까지 수심에 최대 수 cm 오차가 있을 수 있습니다.",
                age / 3600.0, o[0], o[1], o[2]);
        } else {
            RCLCPP_WARN(this->get_logger(),
                "[Hydro] 대기압 영점이 %.0f시간 지나 잠정값으로도 쓸 수 없습니다 (한계 %.0f시간).",
                age / 3600.0, atm_zero_max_age_ / 3600.0);
        }

        // ── q 영점: 확정 적재. 재포착에 물속 정지가 필요해 자동으로 못 잡는다 ──
        if (q_ok && age <= q_zero_max_age_) {
            q_offset_ = q_off; q_zero_captured_ = true; q_zero_from_air_ = (q_air != 0);
            RCLCPP_INFO(this->get_logger(),
                "[Hydro] q 영점 적재 (%.0f시간 전, %s): %.4f mbar — 차압은 날씨가 상쇄되어 "
                "하루를 가도 0.053 mbar 이내다(3.87일 실측).",
                age / 3600.0, q_zero_from_air_ ? "공기 Δb" : "물속", q_off);
        } else if (q_ok) {
            RCLCPP_WARN(this->get_logger(),
                "[Hydro] q 영점이 %.0f시간 지나 버립니다 (한계 %.0f시간) -> 속도는 상대값입니다.",
                age / 3600.0, q_zero_max_age_ / 3600.0);
        }
        return atm_captured_;
    }

    void save_zero_file() {
        // 원자적 쓰기 — 쓰다 죽어도 반쯤 쓰인 파일이 남지 않는다 (magneto_cal.py 방식)
        const std::string tmp = zero_path_ + ".tmp";
        FILE *fp = fopen(tmp.c_str(), "w");
        if (!fp) {
            RCLCPP_WARN(this->get_logger(), "[Hydro] 영점 저장 실패 (%s)", tmp.c_str());
            return;
        }
        // 쓰기 오류를 본다 (2026-12-04). 예전에는 fprintf/fclose 결과를 안 보고 rename 해서,
        // 디스크가 가득 차면 **잘린 임시 파일이 멀쩡한 영점 파일을 덮었다.**
        bool bad = false;
        bad |= fprintf(fp, "# hydro_estimator_node 영점 (자동 생성 — 손으로 고치지 말 것)\n") < 0;
        bad |= fprintf(fp, "# epoch_sec  ch0_mbar  ch1_mbar  ch2_mbar  q_offset_mbar  q_valid  q_from_air\n") < 0;
        bad |= fprintf(fp, "%.3f %.4f %.4f %.4f %.4f %d %d\n", wall_seconds(),
                atm_offset_[0], atm_offset_[1], atm_offset_[2],
                q_offset_, q_zero_captured_ ? 1 : 0, q_zero_from_air_ ? 1 : 0) < 0;
        bad |= fflush(fp) != 0;
        bad |= fclose(fp) != 0;
        if (bad) {
            remove(tmp.c_str());
            RCLCPP_WARN(this->get_logger(), "[Hydro] 영점 저장 실패 — 쓰기 오류 (%s). 기존 파일을 그대로 둡니다.", tmp.c_str());
            return;
        }
        if (rename(tmp.c_str(), zero_path_.c_str()) != 0)
            RCLCPP_WARN(this->get_logger(), "[Hydro] 영점 파일 교체 실패 (%s)", zero_path_.c_str());
    }

    // =========================================================================
    //  대기압 영점 포착
    // =========================================================================
    // EKF(state_estimation_ekf_node.cpp:612-649)의 구현을 그대로 베끼지 않는다.
    // 거기엔 게이트가 `raw_p >= 100 mbar` 하나뿐이라, **물속에서 respawn 되면
    // ~1100 mbar를 "대기압"으로 평균 내고 1 m 깊이에서 영원히 0.0 = "수면"을
    // 보고한다.** 여기서는 세 가지를 더 본다:
    //   1) 평균이 아니라 중앙값  — 글리치 한 샘플에 면역
    //   2) 산포 한계             — 벤치는 조용하고 물에 떠 있으면 시끄럽다
    //   3) [900,1100] 타당 범위  — 잠긴 상태를 직접 거부
    // 거부해도 포기하지 않고 계속 다시 시도한다. 이유를 로그로 남기므로,
    // 게이트가 빡빡해서 못 잡는 경우에도 "왜 수심이 안 나오는지"를 알 수 있다.
    struct Stat { float med, p05, p95; };

    static Stat stat_of(std::vector<float> v) {
        if (v.empty()) return Stat{ NAN, NAN, NAN };   // n-1 언더플로로 범위 밖을 읽지 않게
        std::sort(v.begin(), v.end());
        const size_t n = v.size();
        auto at = [&](double q) { return v[std::min(n - 1, (size_t)(q * (n - 1) + 0.5))]; };
        return Stat{ at(0.50), at(0.05), at(0.95) };
    }

    void collect_atm(const float p[3], const bool alive[3]) {
        // 서비스로 강제한 경우가 아니면 웜업을 기다린다
        if (!force_recapture_) {
            const double el = (this->now() - node_start_time_).seconds();
            if (el < warmup_sec_) {
                if (el - last_warmup_log_ >= 30.0) {
                    last_warmup_log_ = el;
                    RCLCPP_INFO(this->get_logger(),
                                "[Hydro] 대기압 영점 웜업 대기 (%.0f / %.0f초) — %s",
                                el, warmup_sec_,
                                atm_captured_ ? "그때까지 수심은 파일의 잠정 영점으로 나갑니다"
                                              : "수심은 아직 NaN입니다");
                }
                return;
            }

            // ── 자동 포착의 "물속" 가드 (2026-12-04) ─────────────────────────────────
            // 아래 [900,1100] mbar 게이트는 수심 약 0.87 m 미만을 못 막는다 — 바닥이 0.40 m 인
            // 수조에서는 **항상 통과한다.** 그래서 서비스를 띄우고 3분 안에 입수해 가만히 있으면
            // (WAIT·static) t≈180초에 그 수심이 "대기압"으로 박혀 이후 수심이 그만큼 얕게 나오고,
            // 영점 파일까지 그 값으로 덮였다(다음 기동의 잠정값이 된다). 지금까지 23번의 자동
            // 교체는 전부 공기 중이었지만(그 순간 정압이 기동 직후 값의 ±0.45 mbar 안), 걸리면
            // 아무 표시가 없다. btn1 경로의 "게이지 5 mbar" 판정을 그대로 쓸 수는 없다 — 잠정
            // 영점은 날씨만으로도 ±8 mbar 틀려서(12-01 +8.2, 12-02 −5.5) 공기 중인데 거부된다.
            // 그래서 **이번 세션 안의 상대 변화**로 본다:
            //   rose : 정압(1초 저역)이 기동 후 최솟값보다 atm_wet_rise_mbar 넘게 올라와 있다 = 기동 뒤 입수
            //   wet  : 영점 파일이 1시간 안의 것이고 그 영점 기준 게이지가 btn1 한계를 넘는다 = 물속 respawn
            // 걸리면 포착을 **미룬다**(실패 횟수로 세지 않는다). 공기 중으로 나오면 그때 잡는다.
            const bool rose = atm_wet_rise_mbar_ > 0.0 && std::isfinite(st_lpf_)
                              && (st_lpf_ - st_min_) > atm_wet_rise_mbar_;
            const bool wet  = atm_provisional_ && zero_file_age_ < 3600.0
                              && std::isfinite(last_static_gauge_)
                              && last_static_gauge_ > btn1_max_gauge_mbar_;
            if (rose || wet) {
                reset_collection();
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 30000,
                    "[Hydro] 물속으로 보여 대기압 영점 자동 포착을 미룹니다 (%s). %s. "
                    "공기 중으로 꺼내면 자동으로 잡습니다.",
                    rose ? "기동 뒤 정압이 올랐다" : "파일 영점 기준으로 잠겨 있다",
                    atm_captured_ ? "그때까지 수심은 잠정 영점으로 나갑니다(수 cm 오차 가능)"
                                  : "영점이 없어 수심은 NaN 입니다");
                return;
            }
        }

        for (int i = 0; i < 3; i++) if (alive[i]) acc_[i].push_back(p[i]);
        // 차압도 같은 샘플에서 함께 모은다. 채널별 중앙값의 차가 아니라 **차의 중앙값**을
        // 써야 짝이 맞는다 — 채널마다 유효 샘플 수가 다를 수 있기 때문이다.
        if (alive[ch_front_] && alive[ch_left_] && alive[ch_right_])
            q_air_acc_.push_back((float)((double)p[ch_front_]
                                 - ((double)p[ch_left_] + (double)p[ch_right_]) / 2.0));
        collect_msgs_++;
        if (collect_msgs_ < atm_window_) return;

        // 채널별로 독립 판정한다 — 한 채널이 죽어도 나머지는 영점을 잡는다.
        //
        // **결과를 임시 배열에 모은 뒤 성공한 채널만 반영한다.** 예전에는 거부할 때
        // atm_offset_[i] 에 곧바로 NAN 을 넣었는데, 그러면 물속에서 btn1 을 잘못 눌러
        // 재포착이 거부당하는 순간 **멀쩡하던 영점 숫자가 지워져 수심이 NaN 이 됐다.**
        // (atm_captured_ 를 지키는 것만으로는 부족했다 — 실제 숫자가 여기 있다.)
        int ok_count = 0;
        float new_off[3] = { NAN, NAN, NAN };
        std::string report;
        for (int i = 0; i < 3; i++) {
            char buf[160];
            if ((int)acc_[i].size() < atm_window_ / 2) {
                snprintf(buf, sizeof(buf), "  ch%d: 유효샘플 %zu개 부족 -> 영점 없음\n", i, acc_[i].size());
                report += buf;
                continue;
            }
            const Stat s = stat_of(acc_[i]);
            const float spread = s.p95 - s.p05;
            if (s.med < atm_min_mbar_ || s.med > atm_max_mbar_) {
                snprintf(buf, sizeof(buf),
                         "  ch%d: 중앙값 %.2f mbar 가 [%.0f, %.0f] 밖 -> 거부 (물속에서 잡으려는 것 아닙니까?)\n",
                         i, s.med, atm_min_mbar_, atm_max_mbar_);
                report += buf;
                continue;
            }
            if (spread > atm_spread_max_) {
                snprintf(buf, sizeof(buf),
                         "  ch%d: 산포 %.3f mbar (한계 %.2f) -> 거부 (로봇이 흔들리거나 물에 떠 있습니다)\n",
                         i, spread, atm_spread_max_);
                report += buf;
                continue;
            }
            new_off[i] = s.med;
            ok_count++;
            snprintf(buf, sizeof(buf), "  ch%d: %.4f mbar  (산포 %.3f, 유효 %zu샘플)\n",
                     i, s.med, spread, acc_[i].size());
            report += buf;
        }

        // **reset_collection() 이 q_air_acc_ 를 비우므로 그 전에 통계를 뽑아둔다.**
        const bool  q_air_ok     = ((int)q_air_acc_.size() >= atm_window_ / 2);
        const size_t q_air_n     = q_air_acc_.size();
        Stat        q_air_stat   = {0.0f, 0.0f, 0.0f};
        if (q_air_ok) q_air_stat = stat_of(q_air_acc_);

        reset_collection();

        if (ok_count == 0) {
            // 잠정값을 들고 있으면 실패해도 치명적이지 않다 — 물속 respawn 이 정확히
            // 이 경우다(게이트가 물속 포착을 막아준다). 그래서 잠정값이 있을 때는
            // 몇 번만 시도하고 조용해진다. 없으면 성공할 때까지 계속 시도한다.
            if (atm_captured_) {
                // 쓸 수 있는 값을 이미 들고 있으면 실패해도 치명적이지 않다.
                // 물속 respawn·물속 btn1 이 정확히 이 경우다(게이트가 막아준다).
                if (++atm_retry_ <= 3) {
                    RCLCPP_WARN(this->get_logger(),
                        "[Hydro] 대기압 재포착 실패 (%d/3) — 기존 영점을 유지합니다. 물속이면 정상입니다.\n%s",
                        atm_retry_, report.c_str());
                } else if (atm_retry_ == 4) {
                    RCLCPP_WARN(this->get_logger(),
                        "[Hydro] 대기압 재포착을 포기하고 기존 영점으로 계속 갑니다. "
                        "공기 중으로 꺼낸 뒤 btn1 롱프레스로 다시 잡으십시오.");
                    atm_provisional_ = false;   // 더 시도하지 않는다
                    force_recapture_ = false;
                }
            } else {
                RCLCPP_ERROR(this->get_logger(), "[Hydro] 대기압 영점 포착 실패 — 다시 시도합니다\n%s", report.c_str());
            }
            return;
        }

        // **성공한 채널만 덮어쓴다.** 실패한 채널은 들고 있던 값을 그대로 쓴다 —
        // 잡은 시각이 달라 조금 어긋날 뿐이고, NaN 으로 만드는 것보다 훨씬 낫다.
        for (int i = 0; i < 3; i++) {
            if (std::isfinite(new_off[i]))      atm_offset_[i] = new_off[i];
            else if (std::isfinite(atm_offset_[i])) {
                char buf[120];
                snprintf(buf, sizeof(buf), "  ch%d: 기존 영점 %.4f mbar 유지\n", i, atm_offset_[i]);
                report += buf;
            }
        }

        const bool was_provisional = atm_provisional_;
        atm_captured_    = true;
        atm_provisional_ = false;
        atm_from_file_   = false;   // 이번 세션에서 잡았다 — FLAG_ATM_PROVISIONAL 을 내린다
        atm_retry_       = 0;
        force_recapture_ = false;
        RCLCPP_INFO(this->get_logger(), "=========================================");
        RCLCPP_INFO(this->get_logger(), "[Hydro] 대기압 영점 포착 완료 (%d채널)%s\n%s",
                    ok_count, was_provisional ? " — 잠정값을 교체했습니다" : "", report.c_str());
        RCLCPP_INFO(this->get_logger(), "[Hydro] ※ EKF의 P*_cal 영점과 수백분의 1 mbar 다른 것은 정상입니다 —");
        RCLCPP_INFO(this->get_logger(), "[Hydro]   서로 다른 시각에 독립적으로 잡은 값이라 그렇습니다.");
        RCLCPP_INFO(this->get_logger(), "=========================================");

        // ── 같은 데이터에서 q 영점(Δb)도 뽑는다 ──────────────────────────────
        // 공기 중 차압이 곧 센서 개체차 Δb 다. 공기는 물보다 828배 가벼워 기울기 효과가
        // 20도에서도 0.007 mbar(잡음의 1/27)라 사실상 0이기 때문이다.
        // 이게 없으면 **정지 상태에서 0.39 m/s 를 읽는다**(Δb 실측 0.775 mbar).
        //
        // **물속 영점이 이미 있으면 덮어쓰지 않는다.** 물속 값은 기하 모델 오차까지
        // 그 자세에서 흡수하므로 더 좋다. 역할이 다르다:
        //   · 공기 Δb  : 센서 개체차만. 남는 오차 = dP_hydro 모델 오차
        //   · 물속 영점 : 모델 오차까지 흡수. 단 잡은 그 자세에서만
        // lever_x/z 가 기울기 시험으로 정확해지면 둘이 거의 같아진다.
        if (q_air_ok) {
            const Stat &qs = q_air_stat;
            const float qspread = qs.p95 - qs.p05;
            if (q_zero_captured_ && !q_zero_from_air_) {
                RCLCPP_INFO(this->get_logger(),
                    "[Hydro] 공기 Δb = %.4f mbar (참고). 물속 q 영점 %.4f 가 이미 있어 유지합니다.",
                    qs.med, q_offset_);
            } else if (std::abs((double)qs.med) > q_offset_max_) {
                RCLCPP_WARN(this->get_logger(),
                    "[Hydro] 공기 Δb 가 %.4f mbar 로 너무 큽니다 (한계 %.1f) — q 영점을 채우지 않습니다. "
                    "포트 배정이나 배선을 확인하십시오.", qs.med, q_offset_max_);
            } else {
                q_offset_        = qs.med;
                q_zero_captured_ = true;
                q_zero_from_air_ = true;
                q_lpf_seeded_    = false;
                RCLCPP_INFO(this->get_logger(),
                    "[Hydro] q 영점을 공기 Δb 로 채웠습니다: %.4f mbar (산포 %.4f, %zu샘플).",
                    q_offset_, qspread, q_air_n);
                RCLCPP_INFO(this->get_logger(),
                    "[Hydro]   이걸로 속도가 바로 나옵니다. 남는 오차는 dP_hydro 모델 오차뿐이고, "
                    "물속 정지 상태에서 Speed 를 읽어보면 그 크기가 그대로 보입니다.");
            }
        } else {
            RCLCPP_WARN(this->get_logger(),
                "[Hydro] 세 채널이 동시에 살아있는 샘플이 부족해 q 영점을 못 채웠습니다 (%zu개). "
                "속도는 물속 q 영점을 잡기 전까지 안 나옵니다.", q_air_n);
        }
        save_zero_file();
    }

    void reset_collection() {
        for (int i = 0; i < 3; i++) { acc_[i].clear(); acc_[i].reserve(atm_window_); }
        q_air_acc_.clear();
        collect_msgs_ = 0;
    }

    // =========================================================================
    //  자세 링버퍼 — 압력이 대표하는 "과거 시각"의 자세를 꺼내 쓴다
    // =========================================================================
    // 최신 자세를 그냥 쓰면 안 된다. 압력 샘플은 발행보다 ~72ms 과거의 값이고,
    // 꼬리치기 중에는 그 사이 자세가 수 도 움직인다. 2Hz·진폭 3도면 0.45~0.9 mbar
    // 오차인데 이는 0.8 m/s 동압의 1/4 이다.
    struct AttSample { rclcpp::Time t; double roll, pitch; };

    void attitude_callback(const geometry_msgs::msg::Vector3::SharedPtr msg) {
        // /filtered/attitude_ekf 는 순수값이라 ±5000 인코딩도 yaw 오프셋도 없다.
        att_buf_.push_back(AttSample{this->now(), msg->x, msg->y});
        // 0.64초치면 충분하다 (지연 72ms 의 8배). 넘치면 오래된 것부터 버린다.
        while (att_buf_.size() > 64) att_buf_.pop_front();
        last_att_time_ = this->now();
    }

    void rpm_callback(const std_msgs::msg::Int32::SharedPtr msg) { tail_rpm_ = msg->data; }

    // =========================================================================
    //  대기창 물속 영점 — 입력 이력과 상태 전이
    // =========================================================================
    struct TSample  { rclcpp::Time t; double v; };
    struct WzSample { rclcpp::Time t; double q; bool usable; };
    static constexpr size_t WZ_BUF_MAX = 4096;   // 19.3 Hz × 3분 남짓. 대기가 이보다 길 일은 없다

    static void trim_old(std::deque<TSample> &buf, const rclcpp::Time &now, double window_sec) {
        while (!buf.empty() && (now - buf.front().t).seconds() > window_sec) buf.pop_front();
    }

    // nRF 규약대로 angular_velocity 는 **도/초** 그대로다(REP-103 아님). 문턱도 도/초라
    // 변환하지 않는다. 바이어스도 빼지 않는다 — 로그의 GX/GY/GZ 와 같은 값이어야
    // 오프라인 재현이 된다 (z 바이어스는 세션마다 −0.04~−2.2 도/초로 달라 문턱 5 에
    // 비해 작지 않지만, 문턱 자체가 그 원시값으로 정해졌다).
    void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg) {
        const double x = msg->angular_velocity.x, y = msg->angular_velocity.y, z = msg->angular_velocity.z;
        const rclcpp::Time t = this->now();
        gyro_buf_.push_back(TSample{t, std::sqrt(x * x + y * y + z * z)});
        trim_old(gyro_buf_, t, wz_window_sec_);
    }

    void auto_state_callback(const std_msgs::msg::Int32::SharedPtr msg) {
        last_auto_state_time_ = this->now();
        if (msg->data % 100 == AUTO_STATE_IDLE) idle_forced_ = false;   // 진짜 IDLE 을 받았다
        // **% 100 이 필수다** (2026-10-14): /auto/state 는 100*시나리오ID + 상태 다.
        // 이걸 빼면 state 가 802(static·RUN) 같은 값이 되어 WAIT 도 RUN 도 아닌 것으로
        // 보이고, 대기창 영점이 영원히 수집되지 않는다(전이를 못 본다).
        set_auto_state(msg->data % 100);
    }

    // 전이만 본다. WAIT 로 들어가면 수집 시작, WAIT 에서 RUN 으로 나가면 확정,
    // WAIT 에서 그 밖(IDLE)으로 나가면 주행이 없었으니 버린다.
    void set_auto_state(int s) {
        if (s == auto_state_) return;
        const int prev = auto_state_;
        auto_state_ = s;
        if (s == AUTO_STATE_WAIT)         wz_begin_wait();
        else if (prev == AUTO_STATE_WAIT) {
            if (s == AUTO_STATE_RUN)      wz_decide();
            else                          wz_cancel();
        }
        else if (s == AUTO_STATE_RUN && !idle_forced_) {
            // WAIT 없이 곧장 RUN (start_delay_sec = 0) — 대기창이 없었으니 "확정했는데 없음" 이다.
            // 예전에는 여기서 아무것도 하지 않아 **이전 주행의 영점**이 그대로 나갔다 (2026-12-04).
            // 감시가 강제로 IDLE 로 돌렸다가 돌아오는 경우(idle_forced_)는 같은 주행이므로 지우지 않는다.
            q_wz_ = 0.0; wz_src_ = 0; wz_have_window_ = false;
        }
    }

    // 정지 판정. 수심 변화율은 최근 창의 정압 평균을 시간에 선형회귀한 기울기[mm/s],
    // 자이로는 같은 창의 |ω| 평균[도/초]. 둘 다 있어야 하고 둘 다 문턱 아래여야 정지다.
    // **셋째 조건: 물속이어야 한다.** 공기 중에 가만히 들고 있어도 앞 두 조건은 통과하는데
    // (오히려 물속보다 더 조용하다) 그때의 q 는 물속 영점으로 쓸 수 없다. 2026-10-29 추가.
    bool wz_is_still(double &rate_mm_s, double &gyro_dps, double &gauge) const {
        rate_mm_s = NAN; gyro_dps = NAN;
        // 게이지압은 마지막 유효값을 쓴다 — 신선도는 호출부가 압력 샘플마다 부르는 것으로
        // 보장된다(정압 전멸이면 NaN 이 되어 아래 비교가 false 로 떨어진다).
        gauge = (double)last_static_gauge_;
        // 창의 절반 이상(기본 1초 창에서 10개 — 예전의 박힌 숫자와 같다). 창을 줄이면 같이 준다:
        // 박힌 10 이면 창 0.52초 미만에서 영원히 못 채워 정지 구간이 조용히 0건이 됐다.
        const size_t need = std::max<size_t>(3, (size_t)std::ceil(0.5 * wz_window_sec_ * PRESS_HZ));
        if (rate_buf_.size() >= need) {
            const rclcpp::Time t0 = rate_buf_.front().t;
            double n = 0.0, sx = 0.0, sy = 0.0, sxx = 0.0, sxy = 0.0;
            for (const auto &s : rate_buf_) {
                const double x = (s.t - t0).seconds(), y = s.v;
                n += 1.0; sx += x; sy += y; sxx += x * x; sxy += x * y;
            }
            const double den = n * sxx - sx * sx;
            if (den > 1e-9) {
                const double slope_mbar_s = (n * sxy - sx * sy) / den;
                rate_mm_s = slope_mbar_s / mbar_per_m_ * 1000.0;   // 1 mbar = 10.23 mm
            }
        }
        if (gyro_buf_.size() >= 10) {   // 100 Hz 창에서 0.1초 이상
            double sum = 0.0;
            for (const auto &g : gyro_buf_) sum += g.v;
            gyro_dps = sum / gyro_buf_.size();
        }
        const bool submerged = (active_wz_min_gauge_ <= 0.0)
                             || (std::isfinite(gauge) && gauge >= active_wz_min_gauge_);
        return std::isfinite(rate_mm_s) && std::isfinite(gyro_dps)
            && std::abs(rate_mm_s) < active_wz_rate_max_ && gyro_dps < active_wz_gyro_max_
            && submerged;
    }

    void wz_begin_wait() {
        wz_buf_.clear();
        // 이전 주행의 영점은 여기서 지운다 — 한 행의 영점은 언제나 그 행이 속한 주행의 것.
        q_wz_ = std::numeric_limits<double>::quiet_NaN();
        wz_src_ = 0;
        wz_have_window_ = false;
        // 진입 순간의 문턱을 잠근다. 대기 중 바꿔도 이번 판정은 한 기준으로 간다.
        active_wz_rate_max_      = wz_rate_max_;
        active_wz_gyro_max_      = wz_gyro_max_;
        active_wz_still_min_sec_ = wz_still_min_sec_;
        active_wz_fallback_sec_  = wz_fallback_sec_;
        active_wz_min_samples_   = wz_min_samples_;
        active_wz_min_gauge_     = wz_min_gauge_;
        if (!wz_enable_) {
            RCLCPP_INFO(this->get_logger(), "[Hydro] AUTO 대기 시작 — 대기창 영점은 **꺼져 있음** (wet_zero_enable=false)");
            return;
        }
        RCLCPP_INFO(this->get_logger(),
            "[Hydro] AUTO 대기 시작 — 대기창 물속 영점 수집 (정지 기준: 수심변화 < %.1f mm/s & 자이로 < %.1f dps "
            "& 게이지 >= %.1f mbar, 연속 %.1f초; 없으면 마지막 %.1f초 폴백)",
            active_wz_rate_max_, active_wz_gyro_max_, active_wz_min_gauge_,
            active_wz_still_min_sec_, active_wz_fallback_sec_);
    }

    void wz_cancel() {
        if (wz_enable_)
            RCLCPP_INFO(this->get_logger(),
                "[Hydro] AUTO 대기가 주행 없이 끝남 — 대기창 %zu샘플을 버립니다 (영점 없음)", wz_buf_.size());
        wz_buf_.clear();
    }

    // WAIT → RUN 순간. 파일 머리말의 ①②③.
    void wz_decide() {
        if (!wz_enable_) return;
        const size_t n = wz_buf_.size();
        std::vector<double> v;
        int src = 0;
        size_t a = 0, b = 0;

        // ① still 이 연속 still_min_sec 이상인 구간 — 여러 개면 가장 늦은 것(가장 자리 잡은 상태).
        //   구간 길이는 첫·끝 샘플 간격이 아니라 **샘플 수 × 평균 주기**다. 22샘플이 11 Hz 면(지금은 19.3Hz 라 같은 2초가 39샘플이다)
        //   간격은 1.89초지만 덮는 시간은 2.0초 — 명세의 "2초 = 22샘플"이 이 뜻이다.
        for (size_t i = 0; i < n; ) {
            if (!wz_buf_[i].usable) { i++; continue; }
            size_t j = i;
            while (j + 1 < n && wz_buf_[j + 1].usable) j++;
            const size_t cnt  = j - i + 1;
            const double span = (wz_buf_[j].t - wz_buf_[i].t).seconds();
            const double dur  = (cnt >= 2) ? span * (double)cnt / (double)(cnt - 1) : 0.0;
            if (dur >= active_wz_still_min_sec_) { a = i; b = j; src = 1; }
            i = j + 1;
        }
        if (src == 1) {
            for (size_t k = a; k <= b; k++) v.push_back(wz_buf_[k].q);
        } else if (n > 0) {
            // ② 폴백: 대기 마지막 fallback_sec 초 (정지 여부 무관, q 가 유한한 것만)
            const rclcpp::Time t_end = wz_buf_.back().t;
            bool first = true;
            for (size_t k = 0; k < n; k++) {
                if ((t_end - wz_buf_[k].t).seconds() > active_wz_fallback_sec_) continue;
                if (!std::isfinite(wz_buf_[k].q)) continue;
                if (first) { a = k; first = false; }
                b = k;
                v.push_back(wz_buf_[k].q);
            }
            if ((int)v.size() >= active_wz_min_samples_) src = 2;
            else v.clear();
        }

        if (src == 0) {
            // ③ 영점 없음 — 0 으로 확정한다. q_wz = q 그대로 (기존 동작과 같음). NaN 이 아닌
            //   이유: "확정 전"과 "확정했는데 없음"을 로그에서 구별하기 위해서다.
            q_wz_ = 0.0; wz_src_ = 0; wz_have_window_ = false;
            RCLCPP_WARN(this->get_logger(),
                "[Hydro] 대기창 영점 없음 — 대기 %zu샘플 중 정지 구간 없음, 마지막 %.1f초 유효 샘플도 %d개 미만. "
                "q_wz 는 q_raw − dP_hydro 그대로입니다. (압력·자세 스트림, start_delay_sec 확인)",
                n, active_wz_fallback_sec_, active_wz_min_samples_);
            return;
        }

        std::sort(v.begin(), v.end());
        const double med    = v[v.size() / 2];
        const double spread = v[(size_t)(0.95 * (v.size() - 1))] - v[(size_t)(0.05 * (v.size() - 1))];
        q_wz_ = med; wz_src_ = src; wz_have_window_ = true;
        wz_t0_ = wz_buf_[a].t; wz_t1_ = wz_buf_[b].t;
        const rclcpp::Time now = this->now();
        RCLCPP_WARN(this->get_logger(), "=========================================");
        RCLCPP_WARN(this->get_logger(),
            "[Hydro] 대기창 영점 확보: %.4f mbar  (%s, %zu샘플, 산포 %.4f, 구간 %.1f~%.1f초 전)",
            q_wz_, src == 1 ? "정지 구간" : "**폴백** — 정지 구간 없어 대기 끝 구간 사용",
            v.size(), spread, (now - wz_t0_).seconds(), (now - wz_t1_).seconds());
        if (std::abs(q_wz_) > q_offset_max_)
            RCLCPP_WARN(this->get_logger(),
                "[Hydro]   ※ 영점이 %.1f mbar 를 넘습니다 — 포트 배정이나 배선을 의심하십시오. 그래도 적용합니다.",
                q_offset_max_);
        RCLCPP_WARN(this->get_logger(), "=========================================");
    }

    // 두 각도 사이를 최단 경로로 보간한다. ±180 경계를 넘는 롤에서 값이 튀지 않게.
    static double lerp_angle(double a, double b, double f) {
        double d = std::fmod(b - a + 540.0, 360.0) - 180.0;
        return a + d * f;
    }

    // 목표 시각의 자세를 선형 보간해 돌려준다. 버퍼가 비었거나 낡았으면 false.
    //
    // saturated: 목표를 버퍼 안에서 **감싸지 못해 끝값으로 포화**했다는 표시.
    // 정상 동작에서는 절대 일어나지 않는다 — 버퍼가 0.64초를 덮는데 조회는 0.072초
    // 전이고, 자세는 100Hz(10ms)로 온다. 그래서 포화 = 무언가 잘못됐다는 신호다:
    //   · 뒤쪽 포화 = 자세가 지연보다 낡았다. 자세 스트림이 끊겼거나 느려졌다.
    //     **또는 t_eff 의 부호를 잘못 써서 미래를 조회하고 있다** — 이 경우 항상
    //     최신 자세가 돌아와 **보정을 안 한 것과 똑같아지는데** 겉보기엔 정상이다.
    //     오차가 2배로 커지는 게 아니라 1배로 되돌아가는 것이라 훨씬 잡기 어렵다.
    //   · 앞쪽 포화 = 버퍼가 아직 안 찼다. 기동 직후 수십 ms 동안만 정상이다.
    bool attitude_at(const rclcpp::Time &target, double &roll, double &pitch,
                     bool &saturated) const {
        saturated = false;
        if (att_buf_.empty()) return false;
        if ((this->now() - last_att_time_).seconds() > att_timeout_ms_ * 1e-3) return false;

        // 목표가 버퍼보다 과거/미래면 끝값으로 포화시킨다 (외삽하지 않는다).
        if (target <= att_buf_.front().t) {
            roll = att_buf_.front().roll; pitch = att_buf_.front().pitch;
            // 버퍼가 지연을 덮을 만큼 찼는데도 앞에서 포화하면 비정상이다.
            saturated = (att_buf_.size() >= 16);
            return true;
        }
        if (target >= att_buf_.back().t) {
            roll = att_buf_.back().roll; pitch = att_buf_.back().pitch;
            saturated = true;
            return true;
        }
        for (size_t i = 1; i < att_buf_.size(); i++) {
            const AttSample &a = att_buf_[i - 1], &b = att_buf_[i];
            if (target < b.t) {
                const double span = (b.t - a.t).seconds();
                const double f = (span > 1e-9) ? (target - a.t).seconds() / span : 0.0;
                roll  = lerp_angle(a.roll,  b.roll,  f);
                pitch = lerp_angle(a.pitch, b.pitch, f);
                return true;
            }
        }
        roll = att_buf_.back().roll; pitch = att_buf_.back().pitch;
        return true;
    }

    // 앞 포트가 옆 포트 중점보다 깊이 잠긴 만큼의 정수압 [mbar].
    // 변수명을 u_up 으로 쓴다 — ĝ(아래)와 헷갈리면 식 전체가 뒤집힌다(함정 2).
    double dP_hydro_of(double roll_deg, double pitch_deg) const {
        const double D2R = M_PI / 180.0;
        const double th = pitch_deg * D2R, ph = roll_deg * D2R;
        const double ux = -std::sin(th);
        const double uy =  std::cos(th) * std::sin(ph);
        const double uz =  std::cos(th) * std::cos(ph);
        // d_front − d_mid = −(L · u_up)
        const double dd = -(lever_x_ * ux + lever_y_ * uy + lever_z_ * uz);
        return K_ * dd;
    }

    // =========================================================================
    //  압력 콜백 — 이 노드의 본체
    // =========================================================================
    void pressure_callback(const std_msgs::msg::Float32MultiArray::SharedPtr msg) {
        if (msg->data.size() < 6) return;
        last_press_time_ = this->now();
        got_first_press_ = true;
        // 정지 복구는 **첫 샘플에서 바로** 푼다 (2026-12-04). 예전에는 감시 타이머(0.5초 주기)가
        // 풀 때까지 멀쩡한 샘플에 FLAG_PRESS_STOP 이 붙어 나갔다.
        if (press_stopped_) {
            press_stopped_ = false;
            RCLCPP_WARN(this->get_logger(), "[Hydro] 압력 스트림 복구됨.");
        }

        const float p[3] = { msg->data[0], msg->data[1], msg->data[2] };

        // 채널 유효성. 드라이버는 죽은 채널을 NaN으로 채운다 —
        // **isnan 으로 판정해야 한다. x == NAN 은 항상 false다.**
        // >= 100 은 NaN에도 자동으로 false가 되므로 두 검사가 겹쳐도 안전하다.
        bool alive[3];
        for (int i = 0; i < 3; i++) alive[i] = std::isfinite(p[i]) && p[i] >= 100.0f;

        // 정압 절대압의 저역(약 1초)과 그 기동 후 최솟값 — collect_atm 의 "기동 뒤 입수" 판정용.
        // 한 샘플짜리 튐(ch1 에 ±8~18 mbar 가 실측된다)이 최솟값을 끌어내리지 않게 3점 중앙값을
        // 먼저 건다.
        if (alive[ch_left_] && alive[ch_right_]) {
            st_hist_[st_hist_i_] = 0.5 * ((double)p[ch_left_] + (double)p[ch_right_]);
            st_hist_i_ = (st_hist_i_ + 1) % 3;
            if (st_hist_n_ < 3) st_hist_n_++;
            if (st_hist_n_ == 3) {
                const double a = st_hist_[0], b = st_hist_[1], c = st_hist_[2];
                const double med = std::max(std::min(a, b), std::min(std::max(a, b), c));
                st_lpf_ = std::isfinite(st_lpf_) ? st_lpf_ + 0.05 * (med - st_lpf_) : med;
                st_min_ = std::min(st_min_, st_lpf_);
            }
        }

        // 잠정 적재 상태에서도 재포착을 시도한다. 성공하면 교체하고 잠정 표시를 뗀다.
        if (!atm_captured_ || atm_provisional_ || force_recapture_) collect_atm(p, alive);

        publish(p, alive);
    }

    void publish(const float p[3], const bool alive[3]) {
        const float nan_f = std::numeric_limits<float>::quiet_NaN();
        uint32_t flags = 0;

        if (!alive[ch_front_]) flags |= FLAG_FRONT_DEAD;
        if (!alive[ch_left_])  flags |= FLAG_LEFT_DEAD;
        if (!alive[ch_right_]) flags |= FLAG_RIGHT_DEAD;
        if (atm_captured_)     flags |= FLAG_ATM_ZERO;
        if (atm_captured_ && atm_from_file_) flags |= FLAG_ATM_PROVISIONAL;
        // **상태 플래그는 게이팅하지 않는다.** q 영점의 유무는 포트 생존과 무관한
        // 사실인데, 속도 블록 안에 두면 포트가 죽었을 때 "영점이 없어서 속도가 없나"로
        // 오독된다. CSV 만 보고 원인을 짚으려면 각 플래그가 독립적이어야 한다.
        if (q_zero_captured_) flags |= FLAG_Q_ZERO;
        if (press_stopped_)    flags |= FLAG_PRESS_STOP;

        // 정압 포트의 게이지압 평균. 채널마다 자기 영점을 빼므로, 한쪽이 죽어도
        // 남은 쪽이 자기 영점으로 계속 계산된다.
        double sum = 0.0; int n = 0;
        for (int ch : {ch_left_, ch_right_}) {
            if (!alive[ch] || !std::isfinite(atm_offset_[ch])) continue;
            sum += (double)p[ch] - (double)atm_offset_[ch];
            n++;
        }

        float static_gauge = nan_f, depth = nan_f;
        if (n > 0) {
            static_gauge = (float)(sum / n);
            last_static_gauge_      = static_gauge;
            last_static_gauge_time_ = this->now();
            depth        = (float)(sum / n / mbar_per_m_);
            flags |= FLAG_DEPTH_OK;
            // 하나만 살아남으면 좌우 평균의 롤 상쇄가 깨진다 — 수심이 자세
            // 의존이 되므로 알려야 한다. 반경 0.06 m, 롤 30도에서 약 3 cm.
            if (n == 1) {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 10000,
                            "[Hydro] 정압 포트가 하나뿐입니다 — 롤 상쇄가 깨져 수심이 자세에 의존합니다 "
                            "(롤 30도에서 약 3 cm).");
            }
        }

        // ── 속도(피토) ────────────────────────────────────────────────────
        // **원시 절대압을 그대로 뺀다.** 대기압 영점을 쓰지 않는 이유는 채널별
        // 오프셋이 차압에 상수로만 들어가고 그건 q_offset 이 흡수하기 때문이다.
        // (실측 뒷받침: 3.87일 벤치에서 절대압은 날씨로 5.6~6.3 mbar 흘렀지만
        //  차압의 바닥은 0.053 mbar 였다 — 100배 이상 공통모드 상쇄.)
        float q_raw = nan_f, dph = nan_f, pitch_used = nan_f, q_out = nan_f, speed = nan_f;
        float q_wz_out = nan_f, speed_wz = nan_f;   // 대기창 영점 경로 (필터 없음)
        bool  wz_still_out = false;

        // **정압 포트는 둘 다 살아 있어야 한다.** 하나만 쓰면 유효 측정점이 롤 축(중점)에서
        // 4.4 cm 벗어나 롤 30도에서 2.13 mbar 가 누락되고, v=0.6 이 0.887 로 읽힌다(+48%).
        // 실효 lever_y 를 넣어 보정할 수도 있지만 그러지 않는다 — 정압 포트가 죽는 것은
        // 복구 가능한 운용 상태가 아니라 **분해가 필요한 하드웨어 고장**이다. 어중간하게
        // 보정한 값을 내면 고장을 안고 계속 주행하게 만든다.
        // 수심은 다르다: 한쪽만으로도 (자세 의존이지만) 계속 내야 로봇을 회수할 수 있다.
        const bool have_front = alive[ch_front_];
        int ns = 0; double ssum = 0.0;
        for (int ch : {ch_left_, ch_right_}) { if (alive[ch]) { ssum += p[ch]; ns++; } }

        if (have_front && ns == 1) {
            // 래치만으로는 부족하다 — 간헐 고장이면 ns 가 1과 2를 오가며 래치가 계속
            // 풀려 매 샘플 찍힌다(약 19Hz). 스로틀을 함께 건다.
            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 10000,
                "[Hydro] 정압 포트가 하나뿐이라 **속도를 내지 않습니다**(NaN). 롤 상쇄가 깨져 "
                "롤 30도에서 2.1 mbar 가 누락되기 때문입니다. 수심은 계속 나옵니다. "
                "분해해서 포트를 고치십시오.");
        }

        if (have_front && ns == 2) {
            q_raw = (float)((double)p[ch_front_] - ssum / ns);

            // 대기창 정지 판정용 정압 이력. 절대압 평균의 **기울기**만 쓰므로 대기압 영점이
            // 없어도(웜업 전에도) 판정된다 — q 가 영점을 안 쓰는 것과 같은 이유다.
            rate_buf_.push_back(TSample{last_press_time_, ssum / ns});
            trim_old(rate_buf_, last_press_time_, wz_window_sec_);

            // 자세를 **압력이 대표하는 과거 시각**에서 꺼낸다.
            double roll_u, pitch_u; bool att_sat = false, have_att = false;
            const rclcpp::Time t_eff = last_press_time_ - rclcpp::Duration::from_seconds(pressure_lag_ms_ * 1e-3);
            if (attitude_at(t_eff, roll_u, pitch_u, att_sat)) {
                flags |= FLAG_ATT_FRESH;
                if (att_sat) {
                    flags |= FLAG_ATT_STALE;
                    // 이 경고가 뜨면 지연 보정이 사실상 꺼진 상태다. 자세 스트림을
                    // 먼저 의심하고, 그게 멀쩡하면 t_eff 의 부호를 확인할 것.
                    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 10000,
                        "[Hydro] 자세 링버퍼에서 %.0f ms 전 값을 감싸지 못해 끝값으로 포화했습니다 — "
                        "지연 보정이 사실상 꺼진 상태입니다. 자세 스트림(100Hz)을 확인하십시오.",
                        pressure_lag_ms_);
                }
                pitch_used = (float)pitch_u;
                dph = (float)dP_hydro_of(roll_u, pitch_u);
                last_pitch_used_ = pitch_used; last_dph_ = dph;
                have_att = true;
            } else {
                // **자세가 없으면 속도를 내지 않는다.** 상수 피치로 가정해 계속 내는
                // 폴백을 두었다가 없앴다(2026-08-25). 이유:
                //   1) 추측한 자세로 만든 속도는 측정이 아니라 창작이다. 이 프로젝트는
                //      압력 채널에 대해 **이미 같은 결정**을 했다 — 데이터 없음은 0.0이
                //      아니라 NaN이다(i2c_driver_node.cpp:282-296). 같은 원칙을 적용한다.
                //   2) **잃는 데이터가 없다.** 원시 차압 q_raw 는 자세와 무관하게 그대로
                //      발행·기록되므로, 나중에 어떤 자세 가정으로든 오프라인에서 다시
                //      계산할 수 있다. 폴백이 지켜주던 것이 애초에 없었다.
                //   3) 상수의 근거가 사라졌다. 장착 기준 피치 7.9도는 2026-08-04 에 한 번
                //      잰 값인데, 3.87일 벤치 실측은 -0.45도(범위 -1.03~+0.38)였고 다른
                //      날은 +5.83도였다. 놓는 방식에 좌우되는 값이라 상수가 될 수 없다.
                // 기동 직후 수 초간 자세가 없는 것은 **정상**이므로 ERROR 가 아니라 WARN 이다.
                flags |= FLAG_ATT_MISSING;
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 10000,
                    "[Hydro] 자세가 없어 속도를 내지 않습니다(NaN). 원시 차압 Q_raw 는 계속 기록되므로 "
                    "나중에 오프라인 재계산이 가능합니다.");
            }

            if (have_att && q_zero_captured_) {
                const double q_corr = (double)q_raw - (double)dph - q_offset_;

                // 필터를 먼저, 제곱근은 나중. NaN 한 개가 IIR 상태를 영구히 오염시키므로
                // 유한성 검사를 통과한 값만 넣고, 첫 유효 샘플로 재시드한다.
                if (std::isfinite(q_corr)) {
                    if (!q_lpf_seeded_) { q_lpf_ = q_corr; q_lpf_seeded_ = true; }
                    else {
                        const double dt = 1.0 / PRESS_HZ;             // 압력 실효 주기
                        const double a  = dt / std::max(1e-6, q_lpf_tau_ + dt);
                        q_lpf_ = a * q_corr + (1.0 - a) * q_lpf_;
                    }
                }
                q_out = (float)q_lpf_;

                // 1차 IIR 의 정상상태 잡음 감쇠: sigma_f/sigma = sqrt(a/(2-a)), a = dt/(tau+dt).
                // a<<1 이면 sqrt(dt/2tau) = 1/sqrt(2*tau*f) 로 근사된다(tau=1s, f=11 에서 2% 과대).
                // **q_lpf_ 와 비교하는 문턱은 전부 이 값을 써야 한다.** 원시 sigma 를 쓰면
                // 실효 문턱이 14배로 뛴다 — 아래 뒤바뀜 감시가 실제로 그 실수를 하고 있었다.
                const double sig_f = q_sigma_ / std::sqrt(std::max(1.0, 2.0 * q_lpf_tau_ * PRESS_HZ));
                const double band  = q_deadband_n_ * sig_f;
                if (std::abs(q_lpf_) < band) {
                    speed = 0.0f;
                    flags |= FLAG_Q_DEADBAND;
                } else {
                    const double sgn = (q_lpf_ > 0.0) ? 1.0 : -1.0;
                    speed = (float)(speed_k_ * sgn * std::sqrt(2.0 * std::abs(q_lpf_) * 100.0 / rho_));
                }
                flags |= FLAG_SPEED_OK;

                // 배정 뒤바뀜 감시 — 꼬리가 도는데 q 가 계속 큰 음수면 앞/옆이 바뀐 것이다.
                // PROM 지문(i2c_driver_node)은 **센서 교체**를 잡지만 튜브만 옮긴 경우는
                // 압력값으로만 구별된다. 그 구멍을 이 감시가 메운다.
                //
                // 앞 튜브와 옆 튜브가 바뀌면 보고된 "앞"이 정압, 보고된 "옆" 하나가 전압이 되어
                //   q = 정압 - (전압+정압)/2 = -(전압-정압)/2 = **-(참값)/2**
                // 즉 부호가 뒤집히고 크기가 절반이 된다. 그래서 음수가 결정적 증거다.
                //
                // 문턱은 **필터 후 sigma** 로 잡는다. 원시 sigma(0.189)를 쓰면 문턱이 0.567 mbar 가
                // 되는데 그건 필터된 값 기준으로 14.1 sigma 라, 0.48 m/s 아래의 뒤바뀜을 통째로
                // 놓친다. 하필 **첫 물 시험이 저속**이고 그때가 배선을 확인해야 할 때다.
                // sig_f 로 바꾸면 0.22 m/s 까지 내려간다.
                if (tail_rpm_ > 0 && q_lpf_ < -3.0 * sig_f) {
                    if (++q_neg_run_ == (int)(5.0 * PRESS_HZ)) {   // ~5초
                        flags |= FLAG_Q_NEGATIVE;
                        RCLCPP_ERROR(this->get_logger(),
                            "[Hydro] 꼬리가 도는데 q 가 %.3f mbar 로 계속 음수입니다 — "
                            "앞/옆 포트 배정이 뒤바뀌었거나, 정체압 포트에 기포가 갇혔거나, 막혔습니다.",
                            q_lpf_);
                    } else if (q_neg_run_ > (int)(5.0 * PRESS_HZ)) { flags |= FLAG_Q_NEGATIVE; }
                } else { q_neg_run_ = 0; }
            }

            // 물속 q 영점 자동 포착 (기본 꺼짐). 켤 때의 게이트는 collect_q_zero 참조.
            // 자세가 없으면 dph 가 NaN 이라 수집해도 무의미하다. 명시적으로 막는다 —
            // q 영점은 세션 내내 쓰는 상수라 한 번 오염되면 모든 속도가 틀어진다.
            if (q_zero_collecting_ && have_att) collect_q_zero(q_raw, dph, static_gauge);

            // ── 대기창 물속 영점 ──────────────────────────────────────────
            // q 는 q_offset 을 빼지 않은 (q_raw − dP_hydro) 다 — 이 영점이 Δb 까지 흡수한다.
            const double q_plain = have_att ? ((double)q_raw - (double)dph) : NAN;
            if (wz_enable_ && auto_state_ == AUTO_STATE_WAIT) {
                double rate = NAN, gyro = NAN, gauge = NAN;
                const bool still  = wz_is_still(rate, gyro, gauge);
                // 자세가 없으면 q 가 NaN 이라 중앙값에 못 넣는다. 정지여도 "쓸 수 없음"이다.
                const bool usable = still && std::isfinite(q_plain);
                wz_buf_.push_back(WzSample{last_press_time_, q_plain, usable});
                if (wz_buf_.size() > WZ_BUF_MAX) wz_buf_.pop_front();
                wz_still_out = still;
                RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                    "[Hydro] 대기창 수집 %zu샘플 — 수심변화 %.1f mm/s, 자이로 %.1f dps, 게이지 %.2f mbar -> %s%s",
                    wz_buf_.size(), rate, gyro, gauge, still ? "정지" : "움직임",
                    (still && !usable) ? " (자세 없음 -> 못 씀)" : "");
            }
            if (std::isfinite(q_plain) && std::isfinite(q_wz_)) {
                q_wz_out = (float)(q_plain - q_wz_);
                // 필터도 데드밴드도 없다 — 사후 분석이 같은 식을 오프라인으로 돌려 대조한다.
                const double sgn = (q_wz_out >= 0.0f) ? 1.0 : -1.0;
                speed_wz = (float)(speed_k_ * sgn * std::sqrt(2.0 * std::abs((double)q_wz_out) * 100.0 / rho_));
            }
        }

        auto out = std_msgs::msg::Float32MultiArray();
        out.data.resize(H_LEN);
        out.data[H_DEPTH]    = depth;
        out.data[H_SPEED]    = speed;
        out.data[H_Q]        = q_out;
        out.data[H_QRAW]     = q_raw;
        out.data[H_DPHYDRO]  = dph;
        out.data[H_STATIC]   = static_gauge;
        out.data[H_PITCH]    = pitch_used;
        out.data[H_FLAGS]    = (float)flags;
        // 대기창 물속 영점 (8~14)
        out.data[H_WZ_ZERO]   = (float)q_wz_;
        out.data[H_WZ_SRC]    = (float)wz_src_;
        out.data[H_WZ_T0_AGE] = wz_have_window_ ? (float)(last_press_time_ - wz_t0_).seconds() : nan_f;
        out.data[H_WZ_T1_AGE] = wz_have_window_ ? (float)(last_press_time_ - wz_t1_).seconds() : nan_f;
        out.data[H_WZ_STILL]  = wz_still_out ? 1.0f : 0.0f;
        out.data[H_WZ_Q]      = q_wz_out;
        out.data[H_WZ_SPEED]  = speed_wz;
        hydro_pub_->publish(out);

        // 이관된 /sensor/pressure_calibrated — 영점 포착 전에는 발행하지 않는다.
        // (구 동작 그대로다. data_logger_node 는 그 구간을 초기값 0.0으로 기록하고,
        //  docs/csv_format.md 가 그렇게 설명하고 있다.)
        if (!atm_captured_) return;
        auto cal = std_msgs::msg::Float32MultiArray();
        cal.data.resize(3);
        for (int i = 0; i < 3; i++) {
            // 죽은 채널은 0.0이 아니라 NaN이다 — 이 토픽에서 0.0은 "수면"이라는
            // 지극히 정상적인 값이라, 0.0을 센티넬로 쓰면 "버스 사망"과
            // "수면에 떠 있음"이 같은 값이 된다 (2026-08-20 규약).
            cal.data[i] = (alive[i] && std::isfinite(atm_offset_[i]))
                        ? (float)((double)p[i] - (double)atm_offset_[i])
                        : nan_f;
        }
        pressure_cal_pub_->publish(cal);
    }

    void watchdog() {
        // /auto/state 가 끊기면(auto_scenario_node 사망·재기동) IDLE 로 간주한다. WAIT 에
        // 갇힌 채로 두면 다음 진입의 첫 상태 메시지가 WAIT→WAIT 라 전이를 못 본다.
        if (auto_state_ != AUTO_STATE_IDLE &&
            (this->now() - last_auto_state_time_).seconds() > 1.0) {
            RCLCPP_WARN(this->get_logger(),
                "[Hydro] /auto/state 가 1초 넘게 끊겼습니다 — IDLE 로 간주합니다 (auto_scenario_node 확인).");
            set_auto_state(AUTO_STATE_IDLE);
            idle_forced_ = true;   // 받은 IDLE 이 아니라 만든 IDLE — 복귀 때 주행 중 영점을 지우지 않게
        }

        // q 수집 타임아웃. collect_q_zero() 는 압력 콜백 안에서만 도므로, 압력이 끊기면
        // 거기서는 영원히 판정이 안 된다. 그래서 타이머 쪽에서 본다.
        if (q_zero_collecting_ && (this->now() - q_collect_start_).seconds() > q_collect_timeout_) {
            RCLCPP_ERROR(this->get_logger(),
                "[Hydro] q 영점 수집 시간 초과 (%.0f초, %zu/%d샘플) — 취소합니다. "
                "압력 스트림이 끊겼거나 채널이 죽었습니다.",
                q_collect_timeout_, q_acc_.size(), q_window_);
            q_zero_collecting_ = false;
            q_acc_.clear();
        }

        // 첫 수신 전에는 판정하지 않는다. DDS 발견에 0.5초 넘게 걸리는 일이 흔해서,
        // 그냥 두면 기동할 때마다 "압력 스트림 정지" 오류가 헛발동한다.
        // 대신 한 번도 못 받는 경우는 따로 알린다 — 조용히 죽어 있으면 안 되므로.
        if (!got_first_press_) {
            const double since_start = (this->now() - node_start_time_).seconds();
            if (since_start > 5.0)
                RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 10000,
                                      "[Hydro] 기동 후 %.0f초간 압력을 한 번도 받지 못했습니다 — "
                                      "i2c_driver_node 가 떠 있습니까?", since_start);
            return;
        }
        const double age = (this->now() - last_press_time_).seconds();
        const bool stopped = (age > press_timeout_);
        if (stopped && !press_stopped_)
            RCLCPP_ERROR(this->get_logger(), "[Hydro] 압력 스트림 정지 (%.1f초) — i2c_driver_node 를 확인하십시오.", age);
        // 복구는 pressure_callback 이 첫 샘플에서 푼다. 여기서는 세우기만 한다.
        if (stopped) press_stopped_ = true;

        // 정지 중에는 **이 타이머가 NaN 프레임을 낸다** (2026-12-04). 예전에는 FLAG_PRESS_STOP 이
        // publish() 안에서만 실렸는데 publish() 는 압력 콜백에서만 불려서, 스트림이 멎으면
        // /filtered/hydro 가 그냥 침묵했다 — 소비자와 CSV 는 마지막 수심과 정상 플래그를 계속
        // 들고 있었다("죽은 센서가 옛 값을 계속 낸다" 와 같은 함정).
        if (stopped) {
            std_msgs::msg::Float32MultiArray out;
            out.data.assign(H_LEN, std::numeric_limits<float>::quiet_NaN());
            uint32_t fl = FLAG_PRESS_STOP;
            if (atm_captured_)                   fl |= FLAG_ATM_ZERO;
            if (atm_captured_ && atm_from_file_) fl |= FLAG_ATM_PROVISIONAL;
            if (q_zero_captured_)                fl |= FLAG_Q_ZERO;
            out.data[H_FLAGS]    = (float)fl;
            out.data[H_WZ_ZERO]  = (float)q_wz_;
            out.data[H_WZ_SRC]   = (float)wz_src_;
            out.data[H_WZ_STILL] = 0.0f;
            hydro_pub_->publish(out);
        }
    }

    // 벽시계 [초, epoch]. **영점 파일의 나이에만 쓴다** — 노드 시계는 단조 시계라 세션을 넘는
    // 시각을 표현하지 못한다.
    static double wall_seconds() {
        return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
    }

    // =========================================================================
    //  서비스 — 대기압 영점 재포착
    // =========================================================================
    void handle_zero_atm(const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
                         std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        (void)req;   // Trigger 는 요청 필드가 없다 — 미사용 경고 방어
        if ((this->now() - last_press_time_).seconds() > press_timeout_) {
            res->success = false;
            res->message = "압력 스트림이 정지 상태입니다.";
            return;
        }
        start_recapture("서비스");
        res->success = true;
        res->message = "재포착 시작 — 결과는 저널에 남습니다. 로봇을 흔들지 마십시오.";
    }

    // 재포착 진입점 하나 — 서비스와 버튼이 같은 경로를 쓴다.
    // 웜업을 건너뛴다: 이미 켜져 있던 센서라 예열이 끝났고, 재영점을 누른 사람은
    // 지금 다시 잡히기를 기대한다.
    // **기존 영점을 버리지 않는다.** 예전에는 atm_captured_ 를 즉시 false 로 놓았는데,
    // 그러면 물속에서 btn1 을 누르는 순간 수심이 NaN 이 되고 재포착은 게이트에 막혀
    // 영영 실패하므로 **그 잠수 내내 수심이 안 나왔다.** 새 값이 성공해야 교체한다.
    void start_recapture(const char *who) {
        reset_collection();
        force_recapture_ = true;
        atm_retry_       = 0;
        RCLCPP_WARN(this->get_logger(), "[Hydro] 대기압 영점 재포착 시작 (%s, %d샘플 약 %.0f초) — 로봇을 흔들지 마십시오.",
                    who, atm_window_, atm_window_ / PRESS_HZ);
    }

    // =========================================================================
    //  물속 q 영점 — 속도의 절대 기준
    // =========================================================================
    // 왜 필수인가: 장착 기준 피치 7.9도(보정 없는 알려진 갭)만으로 dP_hydro 가
    // 2.365 mbar 다. 1.0 m/s 동압(4.99)의 절반이다. 여기에 포트 간 z 오프셋,
    // 센서별 절대 바이어스, 공기->물 온도차가 더해진다. 이 영점 하나가 그걸
    // **한꺼번에** 뺀다. 남는 것은 그 자세에서 벗어난 만큼이고 dP_hydro 가 처리한다.
    //
    // 유효기간: 3.87일 벤치 실측에서 차압의 블록평균 표준편차가 10분~6시간 구간에
    // 0.053 mbar 로 **평평했다**(다시 커지지 않았다 = random walk 없음). 즉 한 번
    // 잡으면 하루를 가도 0.053 mbar 이내다 — 1.0 m/s 에서 0.53 %.
    void handle_zero_q(const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
                       std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        (void)req;
        if ((this->now() - last_press_time_).seconds() > press_timeout_) {
            res->success = false; res->message = "압력 스트림이 정지 상태입니다."; return;
        }
        // 자세가 없으면 dP_hydro 를 못 구해 영점이 무의미하다. q 영점은 세션 내내 쓰는
        // 상수라 한 번 오염되면 모든 속도가 틀어지므로, 조용히 실패하지 말고 여기서 막는다.
        if ((this->now() - last_att_time_).seconds() > att_timeout_ms_ * 1e-3) {
            res->success = false;
            res->message = "자세가 없습니다 — dP_hydro 를 못 구해 영점이 무의미합니다. IMU/EKF 를 확인하십시오.";
            return;
        }
        q_acc_.clear();
        q_zero_collecting_ = true;
        q_collect_start_   = this->now();
        RCLCPP_WARN(this->get_logger(),
            "[Hydro] 물속 q 영점 수집 시작 (%d샘플 약 %.0f초) — 로봇을 물속에 정지시켜 두십시오.",
            q_window_, q_window_ / PRESS_HZ);
        res->success = true;
        res->message = "수집 시작 — 결과는 저널에 남습니다. 꼬리를 멈추고 흐름이 없게 하십시오.";
    }

    // btn1 롱프레스 = 대기압 영점 재포착 (+ 공기 Δb 로 q 영점 자동 충전).
    //
    // **공기 중 전용이다.** 물속 q 영점은 여기 붙이지 않는다 — 욕조 시험에서 오차가
    // 실제로 보였을 때만 쓰는 선택 사항이라(docs/todo.md 4장) 버튼에 얹어 두면
    // 잘못 눌렀을 때 쓸모없는 실패 로그만 쌓인다. 필요하면 /hydro/zero_q 를 부른다.
    //
    // 잠김 확인만 남긴다. **이건 지우면 안 된다** — 얕게 잠긴 채 누르면 그 깊이가
    // [900,1100] 타당성 게이트를 **통과해** 대기압으로 박히고, 그 세션 내내 수심이
    // 그만큼 어긋난 채 아무 표시도 없다. 조용히 틀리느니 시끄럽게 거부하는 편이 낫다.
    // (실측: 8 mbar 에서 통과시켰더니 8 cm 가 그대로 영점에 들어갔다.)
    //
    // 문턱 5 mbar 근거는 **공기 중 게이지압이 얼마나 커질 수 있느냐**다. 기압 표류
    // 실측이 하루 최악 3.4 mbar 이고, atm_zero_max_age_sec(기본 하루)가 그보다 묵은
    // 영점은 아예 적재하지 않으므로 **공기 중에서 3.4 mbar 를 넘을 수 없다.** 5 는
    // 그 위, 그리고 수면에 떠 있을 때의 잠김(5 cm 이상)보다는 아래다.
    // 정말 공기 중인데 거부당하면 /hydro/zero_atm 으로 우회한다.
    void btn1_long_press() {
        // 영점이 아예 없으면 게이지압을 구할 수 없다. 그 상태는 사실상 첫 기동이라
        // 공기 중일 수밖에 없으므로 판정 없이 진행한다.
        if (atm_captured_) {
            // **신선도를 확인한다.** last_static_gauge_ 는 마지막으로 유효했던 값이라
            // 압력이 끊기거나 재포착이 진행 중이면 몇 초 묵은 값일 수 있다. 그걸로
            // 판정하면 잠긴 상태를 공기로 오독한다(실측: 8 mbar 값을 들고 29 mbar 를 판정).
            const double age = (this->now() - last_static_gauge_time_).seconds();
            if (!std::isfinite(last_static_gauge_) || age > press_timeout_) {
                RCLCPP_ERROR(this->get_logger(),
                    "[Hydro] 정압을 읽지 못해 공기인지 물속인지 판정할 수 없습니다 — 대기압 영점을 잡지 않습니다. "
                    "압력 스트림과 정압 포트를 확인하십시오.");
                return;
            }
            if (last_static_gauge_ > btn1_max_gauge_mbar_) {
                RCLCPP_ERROR(this->get_logger(),
                    "[Hydro] 물속으로 보입니다 (게이지압 %.2f mbar, 약 %.0f cm) — 대기압 영점을 잡지 않습니다. "
                    "물 밖으로 꺼낸 뒤 다시 누르십시오. (정말 공기 중이면 /hydro/zero_atm 으로 강제)",
                    last_static_gauge_, last_static_gauge_ / mbar_per_m_ * 100.0);
                return;
            }
        }
        start_recapture("버튼1 롱프레스");
    }

    void collect_q_zero(float q_raw, float dph, float static_gauge) {
        if (!std::isfinite(q_raw) || !std::isfinite(dph)) return;
        q_acc_.push_back((double)q_raw - (double)dph);
        if ((int)q_acc_.size() < q_window_) return;

        q_zero_collecting_ = false;
        std::vector<double> v = q_acc_;
        std::sort(v.begin(), v.end());
        const double med    = v[v.size() / 2];
        const double spread = v[(size_t)(0.95 * (v.size() - 1))] - v[(size_t)(0.05 * (v.size() - 1))];

        // 거부 조건. 실패해도 조용히 넘어가지 않고 이유를 남긴다.
        const char *why = nullptr;
        if (!std::isfinite(static_gauge) || static_gauge < min_submerged_)
            why = "잠기지 않았습니다 (게이지압이 낮습니다)";
        else if (spread > q_spread_max_)
            why = "산포가 큽니다 (흐르고 있거나 꼬리가 돌고 있습니다)";
        else if (std::abs(med) > q_offset_max_)
            why = "값이 너무 큽니다 (포트 배정이나 기하가 틀렸을 수 있습니다)";
        if (why) {
            RCLCPP_ERROR(this->get_logger(),
                "[Hydro] q 영점 거부 — %s. 중앙값 %.4f mbar, 산포 %.4f, 게이지압 %.2f mbar",
                why, med, spread, static_gauge);
            return;
        }

        q_offset_        = med;
        q_zero_captured_ = true;
        q_zero_from_air_ = false;   // 물속에서 잡았다 — 공기 Δb 가 덮어쓰지 못하게
        q_lpf_seeded_    = false;   // 영점이 바뀌었으니 필터를 다시 시드한다
        RCLCPP_WARN(this->get_logger(), "=========================================");
        RCLCPP_WARN(this->get_logger(),
            "[Hydro] q 영점 확보: %.4f mbar (산포 %.4f, %zu샘플)", q_offset_, spread, q_acc_.size());
        RCLCPP_WARN(this->get_logger(),
            "[Hydro]   당시 수심 %.3f m, 피치 %.2f도, dP_hydro %.4f mbar",
            static_gauge / mbar_per_m_, (double)last_pitch_used_, (double)last_dph_);
        RCLCPP_WARN(this->get_logger(), "=========================================");
        save_zero_file();
    }

    // =========================================================================
    //  버튼 — btn1 롱프레스(정확히 3초)로 대기압 재영점
    // =========================================================================
    // 판정 규칙은 EKF/구 노드와 **똑같이** 맞춘다 (1틱 = 10ms, == 300 에서 1회).
    // 다르게 두면 같은 버튼이 두 노드에서 다른 시점에 반응한다.
    void rc_status_callback(const std_msgs::msg::Int32MultiArray::SharedPtr msg) {
        if (msg->data.size() < 2) return;
        const int32_t btn1 = msg->data[0];
        const int32_t btn2 = msg->data[1];

        // 링크 두절 시 nRF는 버튼을 255로 보낸다. 1->255 전이를 누름의 연장으로
        // 오인하지 않도록 0/1 이 아니면 카운터를 중립으로 되돌린다 (N4와 같은 방어).
        if ((btn1 != 0 && btn1 != 1) || (btn2 != 0 && btn2 != 1)) {
            btn1_counter_ = 0; combo_seen_ = false; return;
        }

        // btn1+btn2 동시는 **AUTO 시나리오 전환**이다(2026-09-03). 조합을 3초 이상
        // 붙들고 있어도 대기압 재영점이 튀어나오지 않게 막는다. 판정 규칙은 EKF 와
        // 같다 — 상대 버튼이 한 번이라도 같이 눌리면 이번 누름은 조합이고, 래치는
        // 둘 다 뗀 뒤에 풀린다.
        if (btn1 == 1 && btn2 == 1) combo_seen_ = true;

        if (btn1 == 1) {
            btn1_counter_++;
            if (btn1_counter_ == 300 && !combo_seen_) btn1_long_press();   // >= 가 아니라 == : 1회만
        } else {
            btn1_counter_ = 0;
        }

        if (btn1 == 0 && btn2 == 0) combo_seen_ = false;
    }

    // ---- 파라미터 ----
    double rho_, gravity_, mbar_per_m_, K_;
    double lever_x_, lever_y_, lever_z_, speed_k_;
    double pressure_lag_ms_, att_timeout_ms_;
    double q_lpf_tau_, q_sigma_, q_deadband_n_, q_offset_max_, q_spread_max_, min_submerged_;
    double q_collect_timeout_;
    int    q_window_;
    bool   combo_seen_ = false;   // btn1+btn2 동시 누름 래치 (재영점 억제용)
    double warmup_sec_, atm_spread_max_, atm_min_mbar_, atm_max_mbar_;
    double atm_zero_max_age_, q_zero_max_age_, press_timeout_;
    int    atm_window_;
    std::string port_map_path_, zero_path_, port_map_note_;

    // ---- 포트 배정 ----
    int ch_front_ = 0, ch_left_ = 1, ch_right_ = 2;

    // ---- 영점 상태 ----
    float  atm_offset_[3];
    bool   atm_captured_    = false;
    bool   atm_provisional_ = false;   // 파일에서 적재만 했고 이번 세션에서 안 잡은 상태
    bool   atm_from_file_   = false;   // 쓰는 영점이 파일 값인가 (FLAG_ATM_PROVISIONAL). 재포착을 포기해도 남는다
    double zero_file_age_   = 1e18;    // 적재한 영점 파일의 나이 [s] (없으면 아주 큰 값)
    // 자동 포착의 물속 가드 (2026-12-04): 정압 절대압의 3점 중앙값 -> 1초 저역 -> 기동 후 최솟값
    double st_hist_[3] = {0.0, 0.0, 0.0}; int st_hist_i_ = 0, st_hist_n_ = 0;
    double st_lpf_ = std::numeric_limits<double>::quiet_NaN();
    double st_min_ = std::numeric_limits<double>::infinity();
    double atm_wet_rise_mbar_ = 3.0;   // 이만큼 오르면 "기동 뒤 입수"로 본다 (약 3 cm). <= 0 이면 끔
    bool   idle_forced_ = false;       // 감시가 /auto/state 끊김으로 IDLE 을 만들었나
    int    atm_retry_       = 0;
    bool   force_recapture_ = false;
    std::vector<float> acc_[3];
    int    collect_msgs_    = 0;
    int    btn1_counter_    = 0;   // 1틱 = 10ms
    double last_warmup_log_ = -1e9;

    // ---- 런타임 ----
    bool   press_stopped_    = false;
    bool   got_first_press_  = false;

    // ---- 속도 상태 ----
    std::deque<AttSample> att_buf_;
    rclcpp::Time  last_att_time_;
    int32_t       tail_rpm_          = 0;
    double        q_offset_          = 0.0;
    bool          q_zero_captured_   = false;
    bool          q_zero_collecting_ = false;
    std::vector<double> q_acc_;
    std::vector<float>  q_air_acc_;   // 대기압 수집 중 함께 모으는 차압 (acc_ 와 형 일치)
    bool          q_zero_from_air_ = false;
    double        wz_min_gauge_      = 3.0;
    double        active_wz_min_gauge_ = 3.0;
    double        q_lpf_             = 0.0;
    bool          q_lpf_seeded_      = false;
    int           q_neg_run_         = 0;
    float         last_pitch_used_   = 0.0f, last_dph_ = 0.0f;
    float         last_static_gauge_ = std::numeric_limits<float>::quiet_NaN();
    double        btn1_max_gauge_mbar_ =  5.0;   // 이 이상 잠기면 btn1 대기압 영점 거부 (약 5 cm)
    rclcpp::Time  last_static_gauge_time_;       // 위 값의 나이 — 낡은 값으로 판정하면 안 된다
    rclcpp::Time q_collect_start_;
    rclcpp::Time node_start_time_, last_press_time_;

    // ---- 대기창 물속 영점 (2026-09-16) ----
    bool   wz_enable_;
    double wz_rate_max_, wz_gyro_max_, wz_still_min_sec_, wz_fallback_sec_, wz_window_sec_;
    int    wz_min_samples_;
    // WAIT 진입 순간에 잠근 값 — 대기 중 파라미터를 바꿔도 이번 판정은 한 기준으로 간다
    double active_wz_rate_max_ = 5.0, active_wz_gyro_max_ = 5.0;
    double active_wz_still_min_sec_ = 2.0, active_wz_fallback_sec_ = 2.0;
    int    active_wz_min_samples_ = 5;
    int    auto_state_ = AUTO_STATE_IDLE;
    rclcpp::Time last_auto_state_time_;
    std::deque<TSample>  rate_buf_;   // (t, 정압 절대압 평균[mbar]) — 변화율 회귀용
    std::deque<TSample>  gyro_buf_;   // (t, |ω|[도/초])
    std::deque<WzSample> wz_buf_;     // WAIT 중 모은 (t, q, 쓸 수 있음)
    double       q_wz_ = std::numeric_limits<double>::quiet_NaN();   // 확정 전 NaN, "없음"이면 0
    int          wz_src_ = 0;
    bool         wz_have_window_ = false;
    rclcpp::Time wz_t0_, wz_t1_;

    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr pressure_sub_;
    rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr   rc_status_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr      attitude_sub_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr             rpm_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr            imu_sub_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr             auto_state_sub_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr    hydro_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr    pressure_cal_pub_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr                zero_atm_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr                zero_q_srv_;
    rclcpp::TimerBase::SharedPtr                                      watchdog_timer_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<HydroEstimatorNode>());
    rclcpp::shutdown();
    return 0;
}
