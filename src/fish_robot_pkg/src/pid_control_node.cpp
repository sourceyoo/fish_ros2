// =============================================================================
//  pid_control_node.cpp
//
//  역할 : 자세 오차를 PID로 보정해 최종 모터 4채널 출력을 만드는 제어기
//
//   [입력] /filtered/attitude  (Vector3)    <- 현재 자세 + 모드 플래그
//          /filtered/angular_rate (Vector3) <- 각속도 [도/초, FLU, 바이어스 제거]
//                                            pitch 각속도 루프의 측정값 (2026-11-04 종속 제어, 기본 켜짐)
//          /rc/command         (Quaternion) <- 조종기 목표값 (수동 모드)
//          /auto/command       (Quaternion) <- 시나리오 목표값 (자동 모드).
//                                            z = 제어 출처 (0 PID / 1 서보 고정 / 2 RL, 아래 참조)
//          /policy/cmd         (Float32MultiArray[4]) <- RL 정책 노드의 핀 명령 (2026-11-05, 아래 참조)
//                                            [0] 핀각 δ[°]  [1] 정지 요청 0/1  [2] 일련번호  [3] 수심 나이[ms]
//          /sensor/tail_rpm    (Int32)      <- 꼬리 RPM (현재는 수집만)
//   [출력] /motor/output       (UInt16MultiArray[4]) -> uart_bridge_node
//          /pid/debug          (Float32MultiArray[13]) -> [kp_pitch, pitch_open_loop, 목표pitch, 목표roll,
//                                 rate_used, 각속도LPF, 각속도오차, pitch_rate_kp, rate_cmd,
//                                 ctrl_src, 정책 δ, 정책 나이 ms, 정지 사유]
//                                 (2026-10-15, 10-31, 11-04, 11-05) data_logger_node 가 CSV 69~72·74~77·86·87~90열로 쓴다. **진단 전용** —
//                                 제어 경로는 이 토픽을 읽지 않는다. 게인과 개루프 스위치는 실행 중
//                                 바뀌므로(ros2 param set, 즉시 반영) "그 순간 무엇으로 제어했나"가
//                                 로그에 함께 남아야 사후 대조가 된다. 목표값도 같이 싣는 이유는
//                                 AUTO 시나리오 목표(/auto/command)와 수동 스틱 목표가 같은 열에
//                                 모여야 모드와 무관하게 "지시한 각도"를 한 열에서 읽을 수 있기 때문이다.
//
//  실행 시점 : 타이머가 아니라 /filtered/attitude 수신 콜백에서 PID를 돌린다.
//              즉 제어 주기 = 자세 발행 주기 = IMU 100Hz에 자동으로 동기화된다.
//
//  출력 채널 배치 : [0]=좌 서보, [1]=우 서보, [2]=요 서보, [3]=꼬리 BLDC 스로틀
//
//  ※ 요 제어 없음 (2026-09-14, 운용자 결정): 요 서보 [2] 는 항상 1500(중앙) 고정이다.
//     조종기 요 스틱(/rc/command z)은 읽지 않고, 헤딩 오차로 서보를 움직이는 요 PID 도
//     없다. 좌우 지느러미 믹싱은 원래 롤·피치만 쓰므로 영향이 없다. 되살릴 때는 git
//     이력에서 kp_yaw 파라미터 시절을 볼 것 — 그때 요 오차가 ±180 경계를 감싸지 않던
//     결함도 같이 고쳐야 한다.
//
//  ※ 제어 출처 — /auto/command z (2026-09-16 서보 고정, 2026-11-05 RL 추가): 요가 비우고 간
//     z 칸을 재활용한다. **요 목표가 아니다.** 해독은 구간으로 한다:
//        z < 0.5        → 0 PID (평상시)
//        0.5 ≤ z < 1.5  → 1 서보 고정 — PID 를 통째로 건너뛰고 [1500,1500,1500,1000] (static 시나리오).
//                         "추력 0, 롤·피치 0" 만으로는 가만히 있지 않기 때문이다 — 목표가 0 이어도
//                         로봇이 기울면 오차가 생기고 PID 가 지느러미를 움직인다.
//        z ≥ 1.5        → 2 RL — pitch 핀을 /policy/cmd 의 δ 로 직접 낸다 (rl 시나리오 RUN 구간).
//     MANUAL 에서는 무시한다(조종기 경로는 z 를 안 쓴다).
//
//  ── RL 회차 (2026-11-05) ────────────────────────────────────────────────────
//  목표: 버튼으로 PID 회차와 RL 회차를 번갈아 돌린다. RL 회차에서는 정책 노드(~/rl/, 이 저장소
//  밖)가 /policy/cmd 로 보낸 핀 각 δ 를 그대로 핀에 싣고, 위험하면 완전 정지한다. 학습된 정책은
//  아직 없다 — 여기는 배관과 안전 장치까지다.
//    u_pitch = clamp(δ, rl_fin_min_deg, rl_fin_max_deg) × fin_us_per_deg      (+δ = +u = 기수 숙임, PID 와 같은 부호)
//    롤 PID · 믹싱(invert_*, servo_rev_*) · constrain_servo · 추력은 PID 경로 그대로.
//  정지 조건 (z = RL 일 때만 검사, 하나라도 걸리면 [1500,1500,1500,1000] 으로 **그 회차가 끝날 때까지
//  래치** — 롤 PID 도 돌리지 않는다. 래치는 AUTO 재진입(상승 에지)에서만 풀린다):
//    1 fin_us_per_deg ≤ 0            (설정 미완)
//    2 /policy/cmd 미수신 또는 rl_max_age 초과 (정책 노드 죽음)
//    3 δ 가 NaN/Inf
//    4 |pitch − p0| > rl_pitch_guard_deg — p0 = RL 시작 직전 1 s(WAIT 끝) 의 pitch 평균. 정책 노드의
//      바닥·기울기 판정과 별개로 하는 이중 검사. 1 s 표본이 50개 미만이면 RL 시작 순간의 pitch 로 대신한다
//    5 정지 요청 = 1                 (정책 노드의 바닥·기울기·수심 입력 판정)
//    6 일련번호가 rl_max_age 동안 안 늚 (정책 노드 멈춤 — 메시지는 오는데 내용이 얼어붙은 경우)
//    7 수심 나이 > rl_max_age × 1000 ms
//  정책 노드는 주행 중이 아닐 때도 10 Hz 로 [0, 0, 일련번호, 나이] 를 보내므로(살아 있음 알림)
//  rl 회차가 시작될 때 메시지는 이미 최신이어야 한다. 수심(/filtered/hydro)은 여기서 구독하지
//  않는다 — 바닥 검사는 정책 노드가 한다. MANUAL·페일세이프·hold·개루프·z=0 경로의 출력은 바뀌지 않는다.
// =============================================================================

#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>
#include <std_msgs/msg/u_int16_multi_array.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>

#include <stdio.h>
#include <stdint.h>
#include <vector>
#include <cmath>
#include <limits>
#include <algorithm>

// 서보 동작 범위: 혼 기준 ±20°.
//   서보는 HS-5086WP — 데이터시트(Specsheet v2.2) Operating Travel: **±60° at 900~2100 us**
//   (center 1500) 이므로 60°/600us = **0.100 °/us**. ±20° 는 ±200us, 즉 1300~1700 다
//   (2026-11-04 정정. 08-26 의 "±400us 에 91°, 0.114°/us → 1325~1675" 는 근거 없는
//   추정이었다). 무부하 속도 0.18 s/60° (4.8 V) → 핀 20° 스윙에 약 60 ms.
// nRF 펌웨어 MotorControl.cpp 는 900~2100 (±60°, 2026-11-28 운용자가 1250~1750 에서 넓힘). 규칙은 "동일"이 아니라
// **"여기 창이 nRF 창 안에 포함될 것"** 이다 — 여기가 더 좁으면 nRF 클램프에는
// 절대 걸리지 않으므로 안전하고, 여기를 nRF 보다 넓히는 것만 금지다 (N5).
// 2026-11-23: 고정 #define 1300/1700 을 파라미터 servo_limit_deg(기본 20 = 같은 1300~1700)로 바꿨다.
//   1500 ± servo_limit_deg × SERVO_US_PER_DEG 로 자른다. nRF 창을 넘는 값은 거부한다 —
//   위 "nRF 창 안에 포함" 규칙을 파라미터 검사로 지킨다.
// 2026-11-28: nRF 창이 900~2100 (서보 데이터시트 전 행정 ±60°)으로 넓어져 상한 25 -> 60.
//   기본 20° 는 그대로. 20° 를 넘기면 혼·핀이 기구적으로 걸리는지 먼저 손으로 확인할 것.
#define SERVO_US_PER_DEG      10.0    // 서보 특성 0.100 °/us 의 역수 (데이터시트, 위 주석)
#define SERVO_LIMIT_DEG_DEF   20.0    // 기본 혼 한계 [°] = 1300~1700
#define SERVO_LIMIT_DEG_NRF   60.0    // nRF MotorControl.cpp 창 900~2100 (2026-11-28) — 이 이상은 거부

// =============================================================================
//  pitch 각속도 종속(cascade) 제어 — 2026-11-04 (10-30 의 PD 형태를 직렬 구조로 교체)
// =============================================================================
//  왜: 각도 P 만으로는 목표 근처에서 제동이 없어 지나치고 되돌아오는 진동이 남는다
//  (11-02 실측: 40·50 % 에서 pitch RMS 1.5~2.5° 로 잡히지만 60 % 에서는 5~9° 로 다시
//  커진다). 교과서적 답은 kd 지만 이 구현은 dt 를 곱하지 않으므로(규칙 5) D 를 켜는
//  순간 게인 의미가 깨진다. 그래서 자이로로 각속도를 **직접 측정**해 안쪽 루프를 만든다.
//
//  구조 (직렬 — 각도 루프의 출력이 각속도 루프의 입력이다):
//    바깥 루프:  rate_cmd = clamp( kp_pitch_angle × 각도오차, ±pitch_rate_max )   [도/초]
//                (2026-11-23 부터 pitch_rate_max 기본 0 = **제한 없음**. 양수를 넣으면 다시 제한한다.
//                 운용자 결정 — 40 °/s 제한이 정지 상태 핀을 10° 로 묶었다. 이제 핀 한계는
//                 servo_limit_deg 하나다.)
//    안쪽 루프:  u_pitch  = pitch_rate_kp × ( rate_cmd − 각속도LPF )               [us]
//  각도 오차는 "얼마나 빨리 돌 것인가" 만 정하고 핀에 직접 가지 않는다. 핀은 오직
//  각속도 오차로 움직인다. 목표에 다가가면 rate_cmd 가 저절로 줄고 각속도 루프가
//  그에 맞춰 핀을 풀어 주므로 지나치지 않는다. 각속도 루프에 I·D 는 없다 — 각속도의
//  정상 오차는 각도가 틀어지는 것으로 나타나 바깥 루프가 흡수하고, 각속도의 미분은
//  각가속도라 자이로 잡음을 그대로 핀에 싣는다.
//
//  10-30~11-03 의 PD 형태 u = kp_pitch×(오차 + kp_pitch_rate×각속도오차) 는 폐기했다
//  (각도 오차가 직접 핀으로 가는 병렬 구조라 각속도 게인을 올리면 각도 게인이 1+4k
//  배로 딸려 올라갔고, 물에서 돈 건 전부 kp_pitch_rate=0 = 순수 각도 P 였다).
//  그 순수 각도 P (u = kp_pitch × 오차) 는 **각속도가 없거나 낡았을 때의 폴백** 으로만
//  남아 있다. 구조 스위치는 두지 않았다 — 각도 P 로 돈 로그는 충분하고(10-19~11-02),
//  원복은 git 으로 한다. Rate_used(CSV 75열) 가 그 행이 종속이었나 폴백이었나를 말한다.
//
//  **단위**: pitch_rate_kp 는 us/(도/초). 기본 2.5 = kp_pitch 10.0 ÷ kp_pitch_angle 4.0
//  — 정지 상태(각속도 0)에서 오차 8.5° → 85 us 로 각도 P 와 같은 세기가 되도록 맞춘
//  출발점이다. 물에서 ros2 param set 으로 1.0 ~ 3.0 사이를 짝지어 비교한다.
//
//  실측 근거:
//    - kp_pitch_angle 4.0 / pitch_rate_max 40 (10-19~10-26 주행 96 RUN, pitch 각속도):
//        static 0.5(p50)/7.1(p90)  straight 4.8/12.8  dive 5.8/19.0  dive_hold 12.9/35.3
//      4.0 의 역수 0.25초 = "틀어진 각도를 0.25초에 지우려는 속도", dive 실측과 맞는다.
//      2.0 은 로봇이 자연히 도는 속도보다 느려 멀쩡히 가는데 제동이 걸렸다. 40 은
//      dive_hold p90 바로 위 — 못 내는 속도를 요구하면 핀이 끝에 붙어 제어가 안 먹는다.
//    - pitch_rate_lpf_tau 0.05 (11-02 straight 18 RUN 의 pitch 각속도 스펙트럼, 2026-11-04):
//        < 1 Hz 7.7 도/초 (실제 기수 운동, kp=0 에서도 0.67 Hz 포포이징)
//        1~2.5 Hz 7.4 (제어 응답·진동 — 각속도 루프가 잡아야 할 대역)
//        2.5~8 Hz 2.2 (작다 — "4 Hz 꼬리 떨림" 은 yaw 축 얘기였다, 75 도/초)
//        > 8 Hz 5.4 = 꼬리 박자의 **2배** 8.3/10.5/13 Hz (추력 40/50/60 %) — 좌우 한 번씩
//          칠 때마다 pitch 충격이 와서 2배다. 추력을 올리면 같이 올라간다.
//      τ 0.05 는 >8 Hz 를 5.4→1.1 로 5배 깎고 1~2.5 Hz 는 94 % 살린다(1.67 Hz 지연 46 ms).
//      0.10 은 지연 77 ms 라 제동이 늦어 1~2.5 Hz 진동을 키운다. 더 줄이려면 0.03(지연
//      29 ms, 잔류 1.7)까지가 여지다. 필터 없이 쓰면 5.4×2.5 = 13.5 us 가 초당 10번 핀을 흔든다.
//
//  ※ 부호: 이 로봇은 **양수 pitch = 기수 아래**로 항공 관례와 반대다 (CLAUDE.md Known
//    gaps). 각속도 부호가 반대면 **제동이 가속이 된다.**
//    **확인됨 (2026-10-31, scripts/rate_sign_check.py)**: 기수 상하 흔들기 1,780 표본,
//    pitch 진폭 64.9°, 각속도 진폭 78.3 °/s, 상관 r = +0.992 → 각속도 y 는 pitch 와 같은
//    부호다. u = +pitch_rate_kp × (rate_cmd − ω) 는 그 부호를 그대로 쓴다. IMU 를 다시
//    장착하면 이 측정은 무효 — 스크립트를 다시 돌릴 것.
//  ※ roll 은 건드리지 않았다. 종속 제어는 pitch 에만 넣는다 — 실측 근거가 pitch
//    각속도뿐이고, roll 까지 동시에 바꾸면 물에서 원인 분리가 안 된다.
// =============================================================================
#define PITCH_RATE_DEFAULT_MAX 0.0f     // [도/초] 목표 각속도 상한. <= 0 = 제한 없음 (2026-11-23, 40 -> 0)

class PidControlNode : public rclcpp::Node {
public:
    // 노드 시계 = **단조 시계(RCL_STEADY_TIME)** (2026-12-04). 이 노드의 this->now() 는 전부
    // "얼마나 지났나"(두절 유예, 각속도·정책 나이, 감시)에만 쓰인다. 기본값인 벽시계로 재면
    // NTP 가 시계를 건너뛰는 순간 그 간격이 통째로 틀어진다 — 이 Pi 는 RTC 배터리가 없어
    // 부팅 때마다 옛 시각에서 출발하고, 네트워크가 붙는 순간 몇 분~며칠을 한 번에 뛴다
    // (와이파이가 늦게 잡히면 세션 도중에 뛴다). 단조 시계는 그 영향을 받지 않는다.
    // ※ rclcpp::Time 은 시계 종류가 다르면 뺄셈에서 예외를 던진다. 이 노드의 Time 멤버는
    //   전부 this->now() 로 채우고, 초기값도 RCL_STEADY_TIME 으로 맞춰 둔다.
    PidControlNode() : Node("pid_control_node", rclcpp::NodeOptions().clock_type(RCL_STEADY_TIME)),
                       // PID 게인: 현재 P만 사용 중 (I/D는 0으로 비활성)
                       // kp 10.0 = 200us / 20°: 오차 1° 당 혼이 1° 꺾이고(0.100°/us 의
                       // 역수), 오차 20° 에서 창 끝(±200us)에 닿는다. (2026-11-04 데이터시트
                       // 정정 — 08-26~11-04 는 0.114°/us 추정으로 8.75 였다.) 이전 3.5 는
                       // 포화에 오차 71° 가 필요해 벤치에서 "찔끔" 움직였다.
                       // ※ 벤치용 정적 배율이다 — 물에서 출렁이면 낮추는 게 §5 튜닝.
                       kp_r_(10.0f), ki_r_(0.0f), kd_r_(0.0f),
                       kp_p_(10.0f), ki_p_(0.0f), kd_p_(0.0f),
                       // pitch 각속도 종속 제어 (2026-11-04).
                       kp_p_angle_(4.0f), rate_kp_(10.0f / 4.0f),
                       rate_max_(PITCH_RATE_DEFAULT_MAX), rate_lpf_tau_(0.05f),
                       rate_max_age_(0.05),
                       i_limit_(300.0f),                       // 적분 와인드업 상한 (ki=0인 지금은 무효)
                       // 서보 방향: 우측 지느러미는 몸 반대편에 **거울상으로 장착**돼
                       // 같은 PWM 증가가 물리적으로 반대 회전이 된다. 실측(2026-08-26):
                       // 피치 명령에 좌우가 반대로 돌고(=물리 롤), 롤 명령에 같이 돌았다
                       // (=물리 피치) — 명령의 자세↔서보 상관은 정상(−0.93/−0.96)이었으므로
                       // 원인은 믹싱이 아니라 장착 방향이다.
                       //
                       // 2026-09-04 벤치에서 PID·스틱을 빼고 /motor/output 에 고정 PWM 을
                       // 직접 꽂아 확인했다: **좌우에 같은 PWM(1675)을 주면 지느러미가
                       // 서로 반대로 벌어진다** = 거울상 장착이 맞다. 따라서 피치(지느러미
                       // 같은 방향)를 내려면 PWM 은 반대여야 하고, 우측만 반전이 옳다.
                       //
                       // 같은 날 이 값을 false 로 잠깐 뒤집었다가 AUTO 시나리오 2(피치 다운)
                       // 에서 양쪽이 반대로 벌어져 되돌렸다. **수동에서 보이던 이상은 이
                       // 값이 아니라 스틱 롤/피치 스왑이 원인이었다** (swap_rc_rp_ 참조) —
                       // 수동만 보고 이 값을 만지면 AUTO 가 깨진다. 판정은 AUTO 로 할 것.
                       servo_rev_l_(false), servo_rev_r_(true),
                       // 축 부호. 피치는 IMU 규약이 항공과 반대(양수 pitch = 기수 아래)라
                       // 뒤집힐 소지가 상시 있다 — 벤치에서 지느러미를 보고 확정할 것.
                       invert_pitch_(false), invert_roll_(false),
                       pitch_open_loop_(false),
                       // 조종기 짐벌 배선 스왑을 파이에서 우회하던 스위치. 조종기 펌웨어를
                       // 고쳤으므로(2026-09-04) 기본값은 false 다 — 켜 두면 두 번 뒤집혀 원위치.
                       swap_rc_rp_(false),
                       // 스틱 부호. 조종기가 스틱 다운에 음수를 보내는데 이 IMU 규약은
                       // 양수가 기수 아래라, 피치만 뒤집어야 다운이 다운이 된다.
                       rc_inv_roll_(false), rc_inv_pitch_(true),
                       // 스틱 데드밴드: 실측(45초 정지)에서 roll 스틱이 중립인데 −12까지
                       // 방황했고(트림 오프셋+잡음), 스로틀이 0→28 스파이크를 냈다.
                       rc_deadband_(15), throttle_deadband_(40),
                       err_sum_roll_(0.0f), err_sum_pitch_(0.0f),
                       prev_err_roll_(0.0f), prev_err_pitch_(0.0f),
                       robot_roll_(0.0f), robot_pitch_(0.0f),
                       // rc_throttle_를 -9999(두절 센티넬)로 시작 -> 첫 조종기 패킷이
                       // 도착하기 전까지는 페일세이프 상태로 묶어둔다.
                       rc_roll_(0), rc_pitch_(0), rc_throttle_(-9999),
                       auto_roll_(0), auto_pitch_(0), auto_throttle_(1000), auto_hold_(false), auto_rl_(false),
                       is_auto_mode_(false),
                       current_rpm_(0),
                       failsafe_timeout_(1.0),                 // 조종기 무수신 허용 시간(초) — rc_failsafe_sec 파라미터 (2026-12-04 운용자 결정 5.0 -> 1.0)
                       last_valid_rc_time_(this->now())
    {
        node_start_time_ = this->now();
        // ── 게인을 ROS 파라미터로 노출 ─────────────────────────────────
        // 물속 튜닝 때 빌드+재시작(약 1분) 없이 즉시 바꾸기 위해서다:
        //   ros2 param set /pid_control_node kp_pitch 10.0
        // 기본값은 위 초기화 목록의 값을 그대로 쓴다 — 진실원은 한 곳이다.
        kp_r_ = (float)this->declare_parameter<double>("kp_roll",  (double)kp_r_);
        ki_r_ = (float)this->declare_parameter<double>("ki_roll",  (double)ki_r_);
        kd_r_ = (float)this->declare_parameter<double>("kd_roll",  (double)kd_r_);
        kp_p_ = (float)this->declare_parameter<double>("kp_pitch", (double)kp_p_);
        ki_p_ = (float)this->declare_parameter<double>("ki_pitch", (double)ki_p_);
        kd_p_ = (float)this->declare_parameter<double>("kd_pitch", (double)kd_p_);
        i_limit_ = (float)this->declare_parameter<double>("i_limit", (double)i_limit_);
        servo_rev_l_ = this->declare_parameter<bool>("servo_reverse_left",  servo_rev_l_);
        servo_rev_r_ = this->declare_parameter<bool>("servo_reverse_right", servo_rev_r_);
        // 축 부호 — 서보 반전과 목적이 다르다. 믹싱 주석의 1)/2) 구분을 볼 것.
        invert_pitch_ = this->declare_parameter<bool>("invert_pitch", invert_pitch_);
        invert_roll_  = this->declare_parameter<bool>("invert_roll",  invert_roll_);
        // pitch 개루프 스위치 (2026-10-14, 판별 실험용). true + AUTO 이면 pitch 핀을 측정 pitch 없이
        // kp_pitch × 목표 pitch 로만 낸다. roll 은 그대로 피드백. 기본 false = 기존 동작과 동일.
        pitch_open_loop_ = this->declare_parameter<bool>("pitch_open_loop", pitch_open_loop_);

        // pitch 각속도 종속 제어 — 전부 live-settable. 파일 상단 설계 주석 참조.
        kp_p_angle_   = (float)this->declare_parameter<double>("kp_pitch_angle",    (double)kp_p_angle_);
        rate_kp_      = (float)this->declare_parameter<double>("pitch_rate_kp",     (double)rate_kp_);
        rate_max_     = (float)this->declare_parameter<double>("pitch_rate_max",    (double)rate_max_);
        rate_lpf_tau_ = (float)this->declare_parameter<double>("pitch_rate_lpf_tau",(double)rate_lpf_tau_);
        rate_max_age_ =        this->declare_parameter<double>("pitch_rate_max_age", rate_max_age_);
        // 핀(서보 혼) 한계 [°] (2026-11-23). (0, SERVO_LIMIT_DEG_NRF=60] 밖이면 기본 20 으로 둔다.
        {
            const double d = this->declare_parameter<double>("servo_limit_deg", SERVO_LIMIT_DEG_DEF);
            if (d > 0.0 && d <= SERVO_LIMIT_DEG_NRF) servo_limit_deg_ = d;
            else RCLCPP_ERROR(this->get_logger(),
                "[PID Control] servo_limit_deg %.1f 는 (0, %.0f] 밖 — 기본 %.0f° 로 둡니다",
                d, SERVO_LIMIT_DEG_NRF, SERVO_LIMIT_DEG_DEF);
        }
        // RL 회차 (2026-11-05, 파일 머리말). 전부 live-settable.
        fin_us_per_deg_ = this->declare_parameter<double>("fin_us_per_deg",     10.0);   // 핀각 δ[°] -> us. 0 이하 = 설정 미완 -> 정지
        rl_max_age_     = this->declare_parameter<double>("rl_max_age",         0.3);    // 정책 메시지·일련번호·수심 나이 허용 [s]
        rl_guard_deg_   = this->declare_parameter<double>("rl_pitch_guard_deg", 55.0);   // |pitch − p0| 상한 [°]
        rl_fin_min_deg_ = this->declare_parameter<double>("rl_fin_min_deg",     -10.0);  // δ 하한 [°]
        rl_fin_max_deg_ = this->declare_parameter<double>("rl_fin_max_deg",     15.0);   // δ 상한 [°]
        swap_rc_rp_   = this->declare_parameter<bool>("swap_rc_roll_pitch", swap_rc_rp_);
        rc_inv_roll_  = this->declare_parameter<bool>("invert_rc_roll",  rc_inv_roll_);
        rc_inv_pitch_ = this->declare_parameter<bool>("invert_rc_pitch", rc_inv_pitch_);
        rc_deadband_       = (int)this->declare_parameter<int64_t>("rc_deadband",       rc_deadband_);
        throttle_deadband_ = (int)this->declare_parameter<int64_t>("throttle_deadband", throttle_deadband_);
        // 조종기 두절 유예 [s] (2026-12-04 파라미터화, 운용자 결정으로 기본 5.0 -> 1.0).
        // MANUAL 에서 링크가 끊기면 **마지막 스틱 명령(추력 포함)을 이 시간만큼 유지한 뒤** 중립으로
        // 간다 — rc_command_callback 이 −9999 를 받으면 값도 시각도 갱신하지 않기 때문이다.
        // 줄이면 두절 뒤 모터가 빨리 멎고, 대신 짧은 끊김에도 추력이 끊긴다. 실측(10-19~12-02
        // MANUAL 244분, 두절 450건): 0.5초 이하 371건 / 0.5~1초 30건 / 1~2초 3건 / 2~5초 20건 /
        // 5초 초과 26건 — 1.0 이면 짧은 끊김의 89 % 를 그냥 넘기고, 긴 두절에서는 1초 만에 멈춘다.
        {
            const double d = this->declare_parameter<double>("rc_failsafe_sec", failsafe_timeout_);
            if (std::isfinite(d) && d >= RC_FAILSAFE_MIN_SEC && d <= RC_FAILSAFE_MAX_SEC) failsafe_timeout_ = d;
            else RCLCPP_ERROR(this->get_logger(),
                "[PID Control] rc_failsafe_sec %.2f 는 [%.1f, %.0f] 밖 — %.1f초로 둡니다",
                d, RC_FAILSAFE_MIN_SEC, RC_FAILSAFE_MAX_SEC, failsafe_timeout_);
        }

        // 런타임 변경 반영. 변경은 WARN 으로 남긴다 — 물속 튜닝에서 "몇 시에 어떤
        // 게인이었나"가 저널에 남아야 CSV 와 대조할 수 있다.
        param_cb_ = this->add_on_set_parameters_callback(
            std::bind(&PidControlNode::on_param_change, this, std::placeholders::_1));

        RCLCPP_INFO(this->get_logger(),
            "=== [PID Control] 게인: roll %.2f/%.2f/%.2f  pitch %.2f/%.2f/%.2f (kp/ki/kd) ===",
            kp_r_, ki_r_, kd_r_, kp_p_, ki_p_, kd_p_);
        RCLCPP_INFO(this->get_logger(),
            "=== [PID Control] 요 제어 없음: 요 서보 1500 고정, 요 스틱·시나리오 요 목표 무시 (2026-09-14) ===");
        RCLCPP_INFO(this->get_logger(),
            "=== [PID Control] 서보 반전: 좌 %d / 우 %d  스틱 데드밴드: rp %d, 스로틀 %d ===",
            servo_rev_l_, servo_rev_r_, rc_deadband_, throttle_deadband_);
        RCLCPP_INFO(this->get_logger(),
            "=== [PID Control] 조종기 두절 유예 rc_failsafe_sec = %.1f초 (MANUAL: 그동안 마지막 명령 유지 뒤 중립) ===",
            failsafe_timeout_);
        RCLCPP_INFO(this->get_logger(),
            "=== [PID Control] 축 부호 반전: 피치 %d / 롤 %d  (서보 반전과 다른 것 — 축 하나만 뒤집는다) ===",
            invert_pitch_, invert_roll_);
        RCLCPP_INFO(this->get_logger(),
            "=== [PID Control] 수동 스틱 롤<->피치 스왑: %d  (AUTO 경로에는 영향 없음) ===", swap_rc_rp_);
        RCLCPP_INFO(this->get_logger(),
            "=== [PID Control] 수동 스틱 부호 반전: 롤 %d / 피치 %d  (AUTO 는 규약이 달라 제외) ===",
            rc_inv_roll_, rc_inv_pitch_);
        RCLCPP_INFO(this->get_logger(),
            "=== [PID Control] pitch 개루프 스위치: %d (기본 0 = 피드백) ===", pitch_open_loop_);
        RCLCPP_INFO(this->get_logger(),
            "=== [PID Control] 런타임 튜닝: ros2 param set /pid_control_node pitch_rate_kp <값>  (각속도 루프 P, 즉시 반영) ===");

        // 종속 제어 게인을 기동 때 명시한다. 어느 게인으로 돌았는지가 journal 에 남아야
        // CSV 와 대조할 수 있다.
        RCLCPP_WARN(this->get_logger(),
            "[PID Control] pitch 각속도 종속 제어: rate_kp=%.3f us/(도/초), "
            "kp_angle=%.2f 1/s, rate_max=%.1f 도/초(0 이하 = 제한 없음), LPF tau=%.3f s, max_age=%.0f ms "
            "(각속도 없으면 각도 P 폴백 u = kp_pitch x 오차)",
            rate_kp_, kp_p_angle_, rate_max_, rate_lpf_tau_, rate_max_age_ * 1000.0);
        RCLCPP_WARN(this->get_logger(),
            "[PID Control] 핀 한계 servo_limit_deg = ±%.1f° -> 서보 %.0f~%.0f us (nRF 창 ±%.0f° 이내만 허용)",
            servo_limit_deg_, 1500.0 - servo_limit_deg_ * SERVO_US_PER_DEG,
            1500.0 + servo_limit_deg_ * SERVO_US_PER_DEG, SERVO_LIMIT_DEG_NRF);

        RCLCPP_INFO(this->get_logger(),
            "=== [PID Control] RL 회차 배관: fin_us_per_deg %.1f, rl_max_age %.2f s, 기울기 가드 %.0f도, δ 범위 [%.0f, %.0f]도 "
            "(/auto/command z=2 에서만 /policy/cmd 를 쓴다) ===",
            fin_us_per_deg_, rl_max_age_, rl_guard_deg_, rl_fin_min_deg_, rl_fin_max_deg_);

        motor_pub_ = this->create_publisher<std_msgs::msg::UInt16MultiArray>("/motor/output", 10);

        // 진단 전용 (13칸, 머리말). 숫자 묶음이라 커스텀 메시지를 만들지 않는 관례를 따른다.
        debug_pub_ = this->create_publisher<std_msgs::msg::Float32MultiArray>("/pid/debug", 10);

        // 이 구독이 제어 루프의 심장이다 (콜백 안에서 PID 연산 + 발행까지 수행)
        // 각속도 구독 (pitch 종속 제어용). depth 1 — 최신값만 쓸모가 있다.
        // 낡은 각속도로 제동을 걸면 진동의 원인이 되므로 쌓아둘 이유가 없다.
        angular_rate_sub_ = this->create_subscription<geometry_msgs::msg::Vector3>(
            "/filtered/angular_rate", 1,
            std::bind(&PidControlNode::angular_rate_callback, this, std::placeholders::_1));

        attitude_sub_ = this->create_subscription<geometry_msgs::msg::Vector3>(
            "/filtered/attitude", 10, std::bind(&PidControlNode::attitude_callback, this, std::placeholders::_1));

        rc_cmd_sub_ = this->create_subscription<geometry_msgs::msg::Quaternion>(
            "/rc/command", 10, std::bind(&PidControlNode::rc_command_callback, this, std::placeholders::_1));

        auto_cmd_sub_ = this->create_subscription<geometry_msgs::msg::Quaternion>(
            "/auto/command", 10, std::bind(&PidControlNode::auto_command_callback, this, std::placeholders::_1));

        rpm_sub_ = this->create_subscription<std_msgs::msg::Int32>(
            "/sensor/tail_rpm", 10, std::bind(&PidControlNode::rpm_callback, this, std::placeholders::_1));

        // RL 정책 명령 (2026-11-05). depth 1 — 최신값만 쓸모가 있다(낡은 핀각을 싣는 건 정지 사유 2 다).
        policy_sub_ = this->create_subscription<std_msgs::msg::Float32MultiArray>(
            "/policy/cmd", 1, std::bind(&PidControlNode::policy_callback, this, std::placeholders::_1));

        // 자세 감시 타이머 (2026-12-04). **제어 타이머가 아니다** — 제어는 여전히 자세 콜백에서만
        // 돈다(CLAUDE.md 규칙 5). 이 타이머는 자세가 끊겼을 때 중립을 내는 일만 한다.
        // 왜: 제어도 페일세이프도 전부 자세 콜백 안에 있어서, EKF 가 죽거나 IMU 가 끊기면 이
        // 노드는 **아무것도 발행하지 않았다.** uart_bridge 는 /motor/output 이 올 때만 nRF 로
        // 쓰므로 Pi 는 중립 패킷조차 보내지 않고, 마지막 추력이 그대로 남는지는 nRF 펌웨어에
        // 달려 있었다(이 저장소에서는 확인할 수 없다).
        watchdog_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100), std::bind(&PidControlNode::watchdog_callback, this));
    }

private:
    void attitude_callback(const geometry_msgs::msg::Vector3::SharedPtr msg) {
        // state_estimation이 roll에 실어 보낸 ±5000 오프셋을 벗겨내 실제 각도를 복원하고,
        // 오프셋 유무 자체를 자동/수동 모드 플래그로 사용한다.
        // (roll 실제 범위는 ±180도라 2500을 넘으면 오프셋이 실린 것이 확실하다)
        if (msg->x > 2500.0f) {
            robot_roll_ = msg->x - 5000.0f;
            is_auto_mode_ = true;
        } else if (msg->x < -2500.0f) {
            robot_roll_ = msg->x + 5000.0f;
            is_auto_mode_ = true;
        } else {
            robot_roll_ = msg->x;
            is_auto_mode_ = false;
        }

        robot_pitch_ = msg->y;
        // msg->z(yaw)는 쓰지 않는다 — 요 제어 없음 (2026-09-14)

        // AUTO 상승 에지 (2026-11-05): RL 정지 래치는 **여기서만** 풀린다. p0 창도 비운다.
        if (is_auto_mode_ && !prev_auto_mode_) {
            if (rl_latched_)
                RCLCPP_WARN(this->get_logger(), "[PID Control] AUTO 재진입 — RL 정지 래치 해제 (직전 사유 %d)", rl_stop_reason_);
            rl_latched_ = false; rl_stop_reason_ = 0; rl_p0_valid_ = false;
            p0_buf_n_ = 0; p0_buf_i_ = 0;
        }
        prev_auto_mode_ = is_auto_mode_;
        last_att_time_ = this->now();   // 자세 감시(watchdog_callback)의 기준
        att_seen_ = true;

        // 각속도 선(先)수거 (2026-12-04). EKF 는 같은 틱의 각속도와 자세를 연달아 발행하는데,
        // 두 메시지가 함께 준비되면 executor 가 어느 콜백을 먼저 돌릴지는 정해져 있지 않다
        // (핸들 주소 순). 자세 콜백이 먼저 돌면 PID 는 **한 틱(10 ms) 묵은 각속도**로 제동을
        // 걸고, 그게 부팅마다 달라질 수 있었다. 그래서 여기서 대기 중인 각속도를 직접 꺼내
        // 먼저 반영한다 — 이미 꺼낸 메시지의 콜백은 executor 가 빈손으로 지나간다.
        // (EKF 도 각속도를 자세보다 먼저 발행하도록 순서를 맞췄다.)
        {
            geometry_msgs::msg::Vector3 rm;
            rclcpp::MessageInfo info;
            while (angular_rate_sub_->take(rm, info)) ingest_rate(rm.y);
        }
        // p0 창: AUTO 중 RL 이 아직 시작되지 않은 동안(= rl 회차의 WAIT) pitch 를 1 s 링에 쌓는다.
        // RL 상승 에지에서 평균을 p0 로 얼린다 (정지 사유 4 의 기준).
        if (is_auto_mode_ && !auto_rl_ && !rl_latched_ && !std::isnan(robot_pitch_)) {
            p0_buf_[p0_buf_i_] = robot_pitch_;
            p0_buf_i_ = (p0_buf_i_ + 1) % P0_BUF_N;
            if (p0_buf_n_ < P0_BUF_N) p0_buf_n_++;
        }
        calculate_pid_control();   // 자세가 갱신될 때마다 즉시 제어 1주기 실행
    }

    void rc_command_callback(const geometry_msgs::msg::Quaternion::SharedPtr msg) {
        // -9999는 nRF52840이 보내는 "조종기 링크 끊김" 센티넬이다.
        // 이 값이 오면 저장된 목표값을 갱신하지 않고 타임스탬프도 찍지 않는다.
        // -> 마지막 정상 수신 시각이 멈추므로 아래 failsafe_timeout_ 검사에 걸린다.
        int16_t incoming_throttle = static_cast<int16_t>(msg->w);
        if (incoming_throttle != -9999) {
            // **스틱 축 스왑 우회 스위치. 지금은 꺼져 있는 것이 정상이다.**
            //
            // 2026-09-04 실측: 조종기 스틱을 가로로만 흔들면 /rc/command 의 y(피치)가,
            // 세로로만 흔들면 x(롤)가 움직였다 — 조종기 짐벌 배선이 뒤바뀌어 있었다
            // (세로축 포텐쇼미터가 roll_pin 에). 그래서 피치 스틱이 롤 명령이 되어
            // "피치를 주는데 지느러미가 롤처럼 반대로 움직인다" 가 나왔다.
            //
            // **근본 수정은 조종기 펌웨어에서 했다** (Input_Manager.cpp 의 roll_pin/
            // pitch_pin #define 교체, 2026-09-04). 그래서 이 스위치는 false 다.
            // 조종기를 고친 채로 이걸 켜면 두 번 뒤집혀 다시 망가진다.
            //
            // ※ 이건 **수동 경로만**의 문제였다. AUTO 는 /auto/command 로 따로 오므로
            //   영향이 없다 — 그래서 서보 반전으로 수동을 맞추면 AUTO 가 틀어지고,
            //   AUTO 를 맞추면 수동이 틀어지는 모순이 생겼다. 두 문제가 겹쳐 서로를
            //   가리고 있었던 것이다(다른 하나는 servo_rev_r_ 주석 참조).
            // ※ /rc/command 원시값은 건드리지 않는다 — 로깅·진단이 원본을 봐야 한다.
            //   그래서 이 스위치를 켜면 CSV 의 RC_R/RC_P 열은 뒤바뀐 채로 남는다.
            if (swap_rc_rp_) {
                rc_roll_  = static_cast<int16_t>(msg->y);
                rc_pitch_ = static_cast<int16_t>(msg->x);
            } else {
                rc_roll_  = static_cast<int16_t>(msg->x);
                rc_pitch_ = static_cast<int16_t>(msg->y);
            }
            // msg->z(요 스틱)는 읽지 않는다 — 요 제어 없음 (2026-09-14).
            // 원본은 data_logger 가 CSV RC_Y 열에 그대로 남긴다.
            rc_throttle_ = incoming_throttle;
            last_valid_rc_time_ = this->now();
        }
    }

    void auto_command_callback(const geometry_msgs::msg::Quaternion::SharedPtr msg) {
        auto_roll_ = static_cast<int16_t>(msg->x);
        auto_pitch_ = static_cast<int16_t>(msg->y);
        // msg->z 는 요 목표가 아니라 **제어 출처**다 (2026-09-16 서보 고정, 2026-11-05 RL, 파일 머리말).
        // 구간 해독 — `z >= 0.5` 하나로 읽으면 2(RL) 가 고정으로 읽힌다.
        auto_hold_ = (msg->z >= 0.5 && msg->z < 1.5);
        auto_rl_   = (msg->z >= 1.5);
        auto_throttle_ = static_cast<int16_t>(msg->w);
        last_auto_cmd_time_ = this->now();   // 신선도 검사(calculate_pid_control 첫머리)의 기준
        auto_cmd_seen_ = true;
    }

    // 꼬리 BLDC RPM 수신 (추후 surge speed 제어에서 사용 예정)
    void rpm_callback(const std_msgs::msg::Int32::SharedPtr msg) {
        current_rpm_ = msg->data;
    }

    // RL 정책 명령 수신 (2026-11-05). 길이 4 미만은 버린다(수신으로 치지 않는다).
    //  [0] 핀각 δ[°]  [1] 정지 요청 0/1  [2] 일련번호(발행마다 +1)  [3] 정책이 쓴 수심의 나이[ms]
    //  일련번호가 **바뀐 시각**을 따로 기억한다 — 메시지는 오는데 내용이 얼어붙은 경우(사유 6)를
    //  도착 시각(사유 2)과 구별하기 위해서다.
    void policy_callback(const std_msgs::msg::Float32MultiArray::SharedPtr msg) {
        if (msg->data.size() < 4) return;
        const rclcpp::Time now = this->now();
        policy_fin_      = msg->data[0];
        policy_stop_     = (msg->data[1] >= 0.5f);
        policy_depth_ms_ = msg->data[3];
        const float seq  = msg->data[2];
        if (!policy_rx_ok_ || seq != policy_seq_) policy_seq_time_ = now;
        policy_seq_     = seq;
        policy_rx_time_ = now;
        policy_rx_ok_   = true;
    }

    // 런타임 게인 변경. ki 를 바꾸면 그 축의 적분 누산을 0으로 리셋한다 —
    // 누산(err_sum_)은 ki=0 인 동안에도 계속 쌓여 ±i_limit 에 붙어 있으므로,
    // 리셋 없이 ki 를 켜면 그 순간 i_limit×ki 만큼 출력이 점프한다.
    // ※ dt 를 게인에 흡수한 구현이라(아래 주의 참조) I/D 게인은 100Hz 기준 값이다.
    rcl_interfaces::msg::SetParametersResult
    on_param_change(const std::vector<rclcpp::Parameter> &params) {
        for (const auto &prm : params) {
            const std::string &n = prm.get_name();
            if (n == "servo_reverse_left")  { servo_rev_l_ = prm.as_bool(); RCLCPP_WARN(this->get_logger(), "[PID Control] 서보 반전 변경: 좌 = %d", servo_rev_l_); continue; }
            if (n == "servo_reverse_right") { servo_rev_r_ = prm.as_bool(); RCLCPP_WARN(this->get_logger(), "[PID Control] 서보 반전 변경: 우 = %d", servo_rev_r_); continue; }
            if (n == "invert_pitch")        { invert_pitch_ = prm.as_bool(); RCLCPP_WARN(this->get_logger(), "[PID Control] 축 부호 변경: 피치 반전 = %d", invert_pitch_); continue; }
            if (n == "invert_roll")         { invert_roll_  = prm.as_bool(); RCLCPP_WARN(this->get_logger(), "[PID Control] 축 부호 변경: 롤 반전 = %d",  invert_roll_);  continue; }
            if (n == "swap_rc_roll_pitch")  { swap_rc_rp_   = prm.as_bool(); RCLCPP_WARN(this->get_logger(), "[PID Control] 수동 스틱 롤<->피치 스왑 = %d", swap_rc_rp_); continue; }
            if (n == "invert_rc_roll")      { rc_inv_roll_  = prm.as_bool(); RCLCPP_WARN(this->get_logger(), "[PID Control] 수동 스틱 부호: 롤 반전 = %d",  rc_inv_roll_);  continue; }
            if (n == "invert_rc_pitch")     { rc_inv_pitch_ = prm.as_bool(); RCLCPP_WARN(this->get_logger(), "[PID Control] 수동 스틱 부호: 피치 반전 = %d", rc_inv_pitch_); continue; }
            if (n == "pitch_open_loop") {
                pitch_open_loop_ = prm.as_bool();
                err_sum_pitch_ = 0.0f; prev_err_pitch_ = 0.0f;   // 켜고 끌 때 적분·미분 상태 비움 (복귀 시 튐 방지)
                RCLCPP_WARN(this->get_logger(), "[PID Control] pitch 개루프 스위치 변경: %d", pitch_open_loop_);
                continue;
            }
            if (n == "rc_deadband")       { rc_deadband_       = (int)prm.as_int(); RCLCPP_WARN(this->get_logger(), "[PID Control] rc_deadband = %d", rc_deadband_); continue; }
            if (n == "throttle_deadband") { throttle_deadband_ = (int)prm.as_int(); RCLCPP_WARN(this->get_logger(), "[PID Control] throttle_deadband = %d", throttle_deadband_); continue; }
            if (n == "servo_limit_deg") {
                const double d = prm.as_double();
                if (!(d > 0.0 && d <= SERVO_LIMIT_DEG_NRF)) {
                    rcl_interfaces::msg::SetParametersResult bad;
                    bad.successful = false;
                    bad.reason = "servo_limit_deg 는 0 초과 60 이하여야 합니다 (nRF 창 900~2100 = ±60°)";
                    RCLCPP_ERROR(this->get_logger(), "[PID Control] %s — 요청 %.2f 거부", bad.reason.c_str(), d);
                    return bad;
                }
                servo_limit_deg_ = d;
                RCLCPP_WARN(this->get_logger(), "[PID Control] 핀 한계 변경: ±%.1f° -> 서보 %.0f~%.0f us",
                            d, 1500.0 - d * SERVO_US_PER_DEG, 1500.0 + d * SERVO_US_PER_DEG);
                continue;
            }
            // 여기부터는 double 파라미터만 온다고 가정하는 구간이다. **타입을 먼저 본다** —
            // 예전에는 이름 검사에 안 걸린 것이 전부 as_double() 로 떨어져, bool 인 use_sim_time
            // 이 오면(예: ros2 param load 로 덤프를 되돌릴 때) ParameterTypeException 이 콜백
            // 밖으로 나가 **노드가 죽었다** (2026-12-04 재현: exit 134).
            if (prm.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) continue;
            // NaN/Inf 게인은 출력을 통째로 NaN 으로 만든다 — 받지 않는다.
            if (!std::isfinite(prm.as_double())) {
                rcl_interfaces::msg::SetParametersResult bad;
                bad.successful = false;
                bad.reason = n + " 에 유한하지 않은 값(NaN/Inf)은 넣을 수 없습니다";
                RCLCPP_ERROR(this->get_logger(), "[PID Control] %s — 거부", bad.reason.c_str());
                return bad;
            }
            if (n == "rc_failsafe_sec") {
                const double d = prm.as_double();
                if (!(d >= RC_FAILSAFE_MIN_SEC && d <= RC_FAILSAFE_MAX_SEC)) {
                    rcl_interfaces::msg::SetParametersResult bad;
                    bad.successful = false;
                    bad.reason = "rc_failsafe_sec 는 0.1 이상 30 이하여야 합니다 (0 이면 MANUAL 이 항상 페일세이프가 된다)";
                    RCLCPP_ERROR(this->get_logger(), "[PID Control] %s — 요청 %.2f 거부", bad.reason.c_str(), d);
                    return bad;
                }
                failsafe_timeout_ = d;
                RCLCPP_WARN(this->get_logger(), "[PID Control] 조종기 두절 유예 변경: %.1f초", d);
                continue;
            }
            const float v = (float)prm.as_double();
            if      (n == "kp_roll")  kp_r_ = v;
            else if (n == "ki_roll")  { ki_r_ = v; err_sum_roll_  = 0.0f; }
            else if (n == "kd_roll")  kd_r_ = v;
            else if (n == "kp_pitch") kp_p_ = v;
            else if (n == "ki_pitch") { ki_p_ = v; err_sum_pitch_ = 0.0f; }
            else if (n == "kd_pitch") kd_p_ = v;
            else if (n == "i_limit")  i_limit_ = v;
            else if (n == "kp_pitch_angle")     kp_p_angle_ = v;
            else if (n == "pitch_rate_kp")      rate_kp_    = v;
            else if (n == "pitch_rate_max")     rate_max_   = v;
            else if (n == "pitch_rate_lpf_tau") rate_lpf_tau_ = v;
            else if (n == "pitch_rate_max_age") rate_max_age_ = (double)v;
            else if (n == "fin_us_per_deg")     fin_us_per_deg_ = (double)v;
            else if (n == "rl_max_age")         rl_max_age_     = (double)v;
            else if (n == "rl_pitch_guard_deg") rl_guard_deg_   = (double)v;
            else if (n == "rl_fin_min_deg")     rl_fin_min_deg_ = (double)v;
            else if (n == "rl_fin_max_deg")     rl_fin_max_deg_ = (double)v;
            else continue;
            RCLCPP_WARN(this->get_logger(), "[PID Control] 게인 변경: %s = %.3f", n.c_str(), v);
            if ((n == "rl_fin_min_deg" || n == "rl_fin_max_deg") && rl_fin_min_deg_ > rl_fin_max_deg_)
                RCLCPP_WARN(this->get_logger(),
                    "[PID Control] RL 핀 범위가 뒤집혔다 (min %.1f > max %.1f) — 쓸 때는 [작은 값, 큰 값] 으로 정렬해 쓴다. "
                    "두 값을 차례로 바꾸는 중이면 무시해도 된다.", rl_fin_min_deg_, rl_fin_max_deg_);
        }
        rcl_interfaces::msg::SetParametersResult res;
        res.successful = true;
        return res;
    }

    // 각속도 수신 (pitch 각속도 루프의 측정값, 2026-10-30)
    //  - y 축만 쓴다 (pitch). FLU 이고 단위는 도/초, 바이어스는 EKF 가 이미 뺐다.
    //  - LPF 는 **여기서** 건다. 꼬리 박자 2배 주파수(8~13 Hz)의 pitch 떨림 5.4 도/초를
    //    제어에 그대로 넣지 않기 위한 것이다. 파일 상단 설계 주석 참조.
    //  - dt 는 발행 간격을 실측해서 쓴다. attitude 와 같은 콜백에서 나오므로
    //    100Hz 가 정상이지만, 고정 0.01 로 가정하면 레이트가 흔들릴 때 시간상수가
    //    조용히 틀어진다 (2026-10-30 의 DDS 중복 전달이 바로 그런 사례였다).
    void angular_rate_callback(const geometry_msgs::msg::Vector3::SharedPtr msg) {
        ingest_rate(msg->y);
    }

    // 각속도 한 표본 반영. 구독 콜백과 자세 콜백의 선수거(take) 양쪽에서 부른다.
    void ingest_rate(const double y) {
        const float raw = (float)y;
        if (!std::isfinite(raw)) return;      // NaN·Inf 는 LPF 상태를 영구 오염시킨다

        const rclcpp::Time now = this->now();
        float dt = 0.01f;
        if (rate_initialized_) {
            const double d = (now - last_rate_time_).seconds();
            // 비정상 간격(음수/정체/과대)은 dt 로 쓰지 않고 공칭값으로 둔다.
            if (d > 0.0 && d < 0.5) dt = (float)d;
        }
        last_rate_time_ = now;

        if (!rate_initialized_) {
            pitch_rate_ = raw;                // 첫 샘플은 필터를 통과시킨다
            rate_initialized_ = true;
        } else if (rate_lpf_tau_ <= 0.0f) {
            pitch_rate_ = raw;                // tau<=0 = 필터 끔
        } else {
            // 1차 IIR. alpha = dt/(tau+dt) 형태라 dt 가 변해도 시간상수가 유지된다.
            const float a = dt / (rate_lpf_tau_ + dt);
            pitch_rate_ += a * (raw - pitch_rate_);
        }
    }

    // 서보 출력 클램프: 기구부가 물리적으로 낼 수 있는 각도 밖으로 나가지 않게 막는다.
    uint16_t constrain_servo(float val) {
        // NaN은 모든 비교가 false라 클램프를 통과하고 (uint16_t)NaN=UB(보통 0)가 된다.
        // 명시적으로 걸러 중립(1500)으로 폴백한다 (N6).
        if (std::isnan(val)) return 1500;
        const float lo = static_cast<float>(1500.0 - servo_limit_deg_ * SERVO_US_PER_DEG);
        const float hi = static_cast<float>(1500.0 + servo_limit_deg_ * SERVO_US_PER_DEG);
        if (val < lo) return static_cast<uint16_t>(lo);
        if (val > hi) return static_cast<uint16_t>(hi);
        return static_cast<uint16_t>(val);
    }

    // BLDC 스로틀 클램프: ESC 표준 PWM 범위(1000~2000us)
    uint16_t constrain_pwm(float val) {
        if (std::isnan(val)) return 1000;   // NaN → 최소 스로틀로 안전 폴백 (N6)
        if (val < 1000.0f) return 1000;
        if (val > 2000.0f) return 2000;
        return static_cast<uint16_t>(val);
    }

    // 자세 감시 (10Hz, 2026-12-04). 자세가 ATT_STALE_SEC 넘게 안 오면 중립을 직접 낸다.
    // 자세가 오는 동안에는 아무것도 하지 않는다 — 그때의 발행자는 자세 콜백 하나뿐이다.
    void watchdog_callback() {
        const rclcpp::Time now = this->now();
        const double age = (now - (att_seen_ ? last_att_time_ : node_start_time_)).seconds();
        if (age <= ATT_STALE_SEC) return;

        auto msg = std_msgs::msg::UInt16MultiArray();
        msg.data = {1500, 1500, 1500, 1000};   // 서보 3개 중립 + 추진 정지
        motor_pub_->publish(msg);
        if (att_seen_) {
            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                "[PID Control] 자세(/filtered/attitude)가 %.1f초째 안 온다 — 중립 [1500,1500,1500,1000] 송출 중 "
                "(EKF·IMU·UART 확인).", age);
        } else if (age > 5.0) {
            // 기동 직후 EKF 초기화(0.5초 남짓)를 기다리는 것은 정상이라 5초까지는 조용히 중립만 낸다.
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                "[PID Control] 기동 후 %.0f초째 자세를 한 번도 못 받았다 — 중립 송출 중 (EKF 가 떴나?).", age);
        }
    }

    void calculate_pid_control() {
        const rclcpp::Time now_ctl = this->now();
        double elapsed_since_last_cmd = (now_ctl - last_valid_rc_time_).seconds();

        // ---- [/auto/command 신선도] 시나리오 노드가 멎었으면 마지막 명령을 쓰지 않는다 (2026-12-04) ----
        // AUTO 는 아래 조종기 페일세이프를 건너뛴다(의도). 그런데 시나리오 노드가 살아 있는지는
        // 아무도 보지 않아서, 그 노드가 주행 중에 죽으면 **마지막 추력이 끝없이 유지됐다**
        // (run_sec 종료 명령이 오지 않는다). 시나리오 노드는 MANUAL 에서도 100Hz 로 중립을 내므로
        // 정상이면 이 나이는 항상 10ms 안팎이다. 끊기면 주행 종료 뒤와 같은 상태(수평 목표,
        // 추력 정지, PID 는 계속)로 둔다.
        if (is_auto_mode_) {
            const bool fresh = auto_cmd_seen_
                               && (now_ctl - last_auto_cmd_time_).seconds() <= AUTO_CMD_STALE_SEC;
            if (!fresh) {
                auto_roll_ = 0; auto_pitch_ = 0; auto_throttle_ = 1000;
                auto_hold_ = false; auto_rl_ = false;
                RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                    "[PID Control] AUTO 인데 /auto/command 가 %.1f초 넘게 안 온다 — 수평·추력 정지로 둔다 "
                    "(auto_scenario_node 확인).", AUTO_CMD_STALE_SEC);
            }
        }

        // ---- [페일세이프] 수동 모드에서 조종기가 끊기면 유예 뒤 중립 출력 후 종료 ----
        // 두 가지 경우를 잡는다:
        //   (1) rc_throttle_ == -9999  : **기동 후 정상 패킷을 한 번도 못 받은 동안**만 참이다.
        //       rc_command_callback 은 −9999 를 받으면 rc_throttle_ 을 갱신하지 않으므로, 한 번
        //       이라도 정상 패킷이 온 뒤에는 이 조건이 다시 참이 되지 않는다.
        //   (2) 타임아웃 (rc_failsafe_sec) : 주행 중 두절은 **전부 여기로** 잡힌다 — nRF 가 −9999 를
        //       보내든 nRF 자체가 죽든, 마지막 정상 수신 시각이 멈추기 때문이다. 즉 두절 뒤
        //       rc_failsafe_sec 동안은 마지막 스틱 명령이 유지된다 (실측 11-02: 4.99초 뒤 정지).
        //       예전 주석은 "(1) 로 즉시 중립" 이라고 적었지만 코드는 처음부터 이렇게 돌았다.
        // ※ 자동 모드(is_auto_mode_)에서는 이 검사를 건너뛴다. 조종기 없이 도는 것이
        //    자율 주행의 정상 동작이기 때문이다.
        if (!is_auto_mode_ && (rc_throttle_ == -9999 || elapsed_since_last_cmd > failsafe_timeout_)) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                "[PID Control] 수동 모드 중 조종기 통신 두절 (Timeout: %.1f초). 모터 정지.", elapsed_since_last_cmd);
            auto motor_output_msg = std_msgs::msg::UInt16MultiArray();
            motor_output_msg.data = {1500, 1500, 1500, 1000};   // 서보 3개 중립 + 추진 정지
            motor_pub_->publish(motor_output_msg);
            return;
        }

        auto motor_output_msg = std_msgs::msg::UInt16MultiArray();
        motor_output_msg.data.resize(4);

        float target_roll, target_pitch;
        uint16_t active_throttle;

        // ---- 목표값 소스 선택 (자동이면 시나리오, 수동이면 조종기) ----
        if (is_auto_mode_) {
            // 0.1도 단위 정수 -> 실제 각도(도)
            target_roll = auto_roll_ * 0.1f;
            target_pitch = auto_pitch_ * 0.1f;
            active_throttle = constrain_pwm(auto_throttle_);   // 시나리오는 이미 PWM 단위로 준다
        } else {
            // 스틱 데드밴드 — **MANUAL 분기에만** 둔다. AUTO 경로(auto_*)에 새면 시나리오
            // 명령이 깎이고, uart_bridge 에서 깎으면 data_logger 의 원시 스틱 기록이
            // 사라져 오늘 같은 잡음 진단이 불가능해진다. 여기가 유일하게 옳은 자리다.
            // roll/pitch 는 소프트(재중심): 경계 불연속 없이 중심 부근 미세 트림을
            // 지킨다. 최대 목표각이 25.5°→24.0° 로 주는 것은 무시한다.
            auto soft_db = [this](int16_t st) -> int16_t {
                if (st >  rc_deadband_) return (int16_t)(st - rc_deadband_);
                if (st < -rc_deadband_) return (int16_t)(st + rc_deadband_);
                return 0;
            };
            // **스틱 부호 — MANUAL 에만 건다. AUTO 와 규약이 다르기 때문이다.**
            //
            // 이 IMU 는 **양수 pitch = 기수 아래**다(항공 규약 반대, 실측 확정).
            // AUTO 시나리오는 그 규약대로 쓰여 있다 — dive 가 pitch = +angle 이다.
            // 반면 조종기는 스틱을 내리면 −256 이 나온다. 그대로 목표각으로 쓰면
            // "다운을 줬는데 기수가 올라간다" 가 된다 (2026-09-04 실기 확인).
            //
            // 그래서 뒤집는 자리는 여기, 수동 분기다. 축 부호(invert_pitch_)나
            // 서보 반전으로 고치면 **AUTO 까지 같이 뒤집혀** 멀쩡한 시나리오가 깨진다.
            // 근본 수정은 조종기의 map() 방향이고, 그쪽을 고치면 이 값을 false 로.
            target_roll  = (rc_inv_roll_  ? -1.0f : 1.0f) * soft_db(rc_roll_)  * 0.1f;
            target_pitch = (rc_inv_pitch_ ? -1.0f : 1.0f) * soft_db(rc_pitch_) * 0.1f;
            // 스로틀은 하드 데드밴드: "의도적 입력 전까지 ESC 는 정확히 1000" 이라는
            // 안전 속성이 연속성보다 중요하다. −9999 센티넬은 위 페일세이프가 이미
            // 걸렀으므로 여기 도달한 rc_throttle_ 은 실제 스틱 값이다.
            int16_t thr = (rc_throttle_ < throttle_deadband_) ? 0 : rc_throttle_;
            // 조종기 스로틀 원시 범위(0~1171)를 ESC PWM 범위(1000~2000)로 선형 사상
            int16_t mapped_throttle = static_cast<int16_t>(thr * (1000.0f / 1171.0f));
            active_throttle = constrain_pwm(1000 + mapped_throttle);
        }

        // ---- [완전 정지] 시나리오가 서보 고정을 요청하면 PID 를 통째로 건너뛴다 ----
        // 목표를 0 으로 주는 것과 다르다: 목표가 0 이어도 로봇이 기울면 오차가 생겨
        // 지느러미가 움직인다. 여기서는 출력 자체를 중립으로 못박아 구동을 끊는다.
        // 적분·미분 상태도 함께 지운다 — 정지 구간의 오차가 쌓여 있다가 다음 주행
        // 시작 순간에 한꺼번에 튀어나오면(와인드업) 그게 곧 첫 동작이 되어 버린다.
        if (is_auto_mode_ && auto_hold_) {
            err_sum_roll_ = 0.0f; err_sum_pitch_ = 0.0f;
            prev_err_roll_ = 0.0f; prev_err_pitch_ = 0.0f;
            motor_output_msg.data[0] = 1500;
            motor_output_msg.data[1] = 1500;
            motor_output_msg.data[2] = 1500;
            motor_output_msg.data[3] = 1000;   // 추력도 끊는다 — 플래그의 뜻이 "완전 정지"다
            motor_pub_->publish(motor_output_msg);
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                "[PID Control] 완전 정지 — 서보 1500 고정, 추력 1000 (PID 건너뜀, 센서만 측정)");
            return;
        }

        // ---- [RL 회차] 정지 래치 / 정지 조건 검사 (2026-11-05, 파일 머리말) ----
        // 래치 중에는 z 가 무엇이든(주행 종료로 0 이 돼도) 그 회차가 끝날 때까지 완전 정지다.
        // 롤 PID 도 돌리지 않는다. 해제는 attitude_callback 의 AUTO 상승 에지에서만.
        const rclcpp::Time now_t = now_ctl;
        float  policy_age_ms = std::numeric_limits<float>::quiet_NaN();
        if (policy_rx_ok_) policy_age_ms = (float)((now_t - policy_rx_time_).seconds() * 1000.0);
        bool rl_active = false;
        if (is_auto_mode_ && !rl_latched_ && auto_rl_) {
            // RL 상승 에지: p0 를 얼린다 (WAIT 마지막 1 s 의 pitch 평균, 표본 부족이면 지금 pitch)
            if (!prev_auto_rl_) {
                if (p0_buf_n_ >= P0_BUF_N / 2) {
                    double sum = 0.0;
                    for (int i = 0; i < p0_buf_n_; i++) sum += p0_buf_[i];
                    rl_p0_ = (float)(sum / p0_buf_n_);
                } else {
                    rl_p0_ = robot_pitch_;
                    RCLCPP_WARN(this->get_logger(),
                        "[PID Control] RL 시작 — WAIT pitch 표본 %d개뿐이라 p0 를 지금 pitch 로 둡니다", p0_buf_n_);
                }
                rl_p0_valid_ = true;
                RCLCPP_WARN(this->get_logger(),
                    "[PID Control] RL 회차 시작 — p0 = %.2f도, 가드 ±%.0f도, fin_us_per_deg %.1f, 정책 나이 %.0f ms",
                    rl_p0_, rl_guard_deg_, fin_us_per_deg_, policy_age_ms);
            }
            int reason = 0;
            if      (fin_us_per_deg_ <= 0.0)                                       reason = 1;
            else if (!policy_rx_ok_ || policy_age_ms > rl_max_age_ * 1000.0)       reason = 2;
            else if (!std::isfinite(policy_fin_))                                  reason = 3;
            else if (std::fabs(robot_pitch_ - rl_p0_) > rl_guard_deg_)            reason = 4;
            else if (policy_stop_)                                                  reason = 5;
            else if ((now_t - policy_seq_time_).seconds() > rl_max_age_)          reason = 6;
            else if (policy_depth_ms_ > rl_max_age_ * 1000.0)                      reason = 7;
            if (reason != 0) {
                rl_latched_ = true; rl_stop_reason_ = reason;
                static const char *why[] = { "", "설정 미완(fin_us_per_deg<=0)", "정책 끊김", "δ NaN/Inf",
                                             "기울기 가드", "정지 요청", "일련번호 정지", "수심 나이 초과" };
                RCLCPP_ERROR(this->get_logger(),
                    "[PID Control] RL 완전 정지 — 사유 %d (%s): δ=%.2f, 정책 나이 %.0f ms, pitch %.1f (p0 %.1f), 수심 나이 %.0f ms. "
                    "AUTO 재진입까지 유지", reason, why[reason], policy_fin_, policy_age_ms, robot_pitch_, rl_p0_, policy_depth_ms_);
            } else {
                rl_active = true;
            }
        }
        prev_auto_rl_ = is_auto_mode_ && auto_rl_;

        if (is_auto_mode_ && rl_latched_) {
            motor_output_msg.data[0] = 1500;
            motor_output_msg.data[1] = 1500;
            motor_output_msg.data[2] = 1500;
            motor_output_msg.data[3] = 1000;
            motor_pub_->publish(motor_output_msg);
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                "[PID Control] RL 정지 래치 중 (사유 %d) — [1500,1500,1500,1000]", rl_stop_reason_);
            // 정지 구간도 로그에 남긴다 — 사유가 CSV 90열에 찍혀야 사후에 가려진다.
            std_msgs::msg::Float32MultiArray dbg;
            dbg.data = { kp_p_, 0.0f, target_pitch, target_roll,
                         0.0f, pitch_rate_, 0.0f, rate_kp_, 0.0f,
                         2.0f, policy_fin_, policy_age_ms, (float)rl_stop_reason_ };
            debug_pub_->publish(dbg);
            return;
        }

        // PID 연산 구역
        // 주의: dt를 곱하지 않는 형태다. 제어 주기가 100Hz로 일정하다는 전제 아래
        //       dt를 게인에 흡수시킨 구현이며, I항은 단순 누산 / D항은 단순 차분이다.
        float err_roll = target_roll - robot_roll_;
        float err_pitch = target_pitch - robot_pitch_;

        // 자세값이 NaN이면(asinf 이상·센서 결함 등) 여기서 적분/미분 상태(err_sum_, prev_err_)에
        // NaN이 스며 재시작 전까지 영구 오염되는 것을 막는다. 상태를 건드리지 않고 안전
        // 출력(서보 중립, 스로틀 유지) 후 반환한다 (N6). 자세 복구 시 깨끗하게 재개된다.
        if (std::isnan(err_roll) || std::isnan(err_pitch)) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                "[PID Control] 자세값 NaN 감지. 이번 주기 서보 중립 출력 (적분 상태 보존).");
            motor_output_msg.data[0] = 1500;
            motor_output_msg.data[1] = 1500;
            motor_output_msg.data[2] = 1500;
            motor_output_msg.data[3] = active_throttle;
            motor_pub_->publish(motor_output_msg);
            return;
        }

        // I항: 오차 누산
        err_sum_roll_ += err_roll;
        err_sum_pitch_ += err_pitch;

        // 안티 와인드업: 누산값을 ±i_limit_로 잘라 적분항이 폭주하지 않게 한다.
        // (제어가 오래 포화 상태에 머물 때 적분이 무한정 커져 복귀가 늦어지는 현상 방지)
        if (err_sum_roll_ > i_limit_) err_sum_roll_ = i_limit_;
        else if (err_sum_roll_ < -i_limit_) err_sum_roll_ = -i_limit_;

        if (err_sum_pitch_ > i_limit_) err_sum_pitch_ = i_limit_;
        else if (err_sum_pitch_ < -i_limit_) err_sum_pitch_ = -i_limit_;

        // D항: 직전 주기 대비 오차 변화량
        float d_roll = err_roll - prev_err_roll_;
        float d_pitch = err_pitch - prev_err_pitch_;

        prev_err_roll_ = err_roll;
        prev_err_pitch_ = err_pitch;

        // 축별 제어 출력 u = P + I + D
        float u_roll = (kp_r_ * err_roll) + (ki_r_ * err_sum_roll_) + (kd_r_ * d_roll);
        // pitch 개루프(판별 실험용): AUTO 이고 스위치가 켜져 있으면 측정 pitch 를 쓰지 않는다.
        // 핀 = kp_pitch × 목표 pitch (dive 15° → 10×15 = 150us → M1 1650 / M2 1350 고정).
        // 적분·미분 상태는 비워 둔다 — 스위치를 끈 순간 쌓인 값이 튀어나오지 않게.
        const bool pitch_ol = is_auto_mode_ && pitch_open_loop_;
        if (pitch_ol) { err_sum_pitch_ = 0.0f; prev_err_pitch_ = 0.0f; }

        // ---- pitch 각속도 종속 제어 (2026-11-04, 파일 상단 설계 주석) ----
        // 각속도를 쓸 수 있는 조건 두 가지 — 어느 하나라도 걸리면 각도 P 로 폴백한다.
        // **0 을 쓰지 않고 식 자체를 바꾸는** 이유: 각속도 0 은 "정지" 를 뜻하므로,
        // 실제로는 돌고 있는데 0 을 넣으면 제동이 아니라 엉뚱한 가속 명령이 된다.
        //   1) 아직 한 번도 못 받음      : 초기화 전
        //   2) 받은 값이 너무 낡음       : EKF 멎음/토픽 끊김. 낡은 각속도로 거는
        //      제동은 이미 지나간 움직임에 반응하는 것이라 진동을 키운다.
        float rate_cmd  = 0.0f;
        float rate_err  = 0.0f;
        bool  rate_used = false;
        if (!pitch_ol && !rl_active) {
            bool fresh = false;
            if (rate_initialized_) {
                const double age = (now_ctl - last_rate_time_).seconds();
                fresh = (age >= 0.0 && age <= rate_max_age_);
                if (!fresh)
                    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                        "[PID Control] 각속도 %.0f ms 지연 -> 이번 주기 각도 P 로 폴백", age * 1000.0);
            } else {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                    "[PID Control] 각속도 미수신 -> 각도 P 로 폴백 (/filtered/angular_rate 가 오나?)");
            }
            if (fresh) {
                // 바깥 루프: 각도오차 → 목표 각속도. rate_max > 0 일 때만 ±rate_max 로 제한한다
                // (2026-11-23 기본 0 = 제한 없음 — 핀은 servo_limit_deg 에서만 잘린다).
                rate_cmd = kp_p_angle_ * err_pitch;
                if (rate_max_ > 0.0f) {
                    if (rate_cmd >  rate_max_) rate_cmd =  rate_max_;
                    else if (rate_cmd < -rate_max_) rate_cmd = -rate_max_;
                }
                rate_err  = rate_cmd - pitch_rate_;
                rate_used = true;
            }
        }

        // u_pitch — 세 갈래. 개루프는 측정값을 전혀 쓰지 않는다(각속도도 측정값이다).
        //   종속:   안쪽 루프 P. 각도 오차는 rate_cmd 에만 들어 있다. 각도 I·D 는 쓰지 않는다.
        //   폴백:   각속도가 없거나 낡을 때만. 각도 P, 11-02 주행과 같은 식.
        float u_pitch;
        if (rl_active) {
            // RL: 정책의 핀각을 그대로. 각도 I·D 상태는 비워 둔다(PID 로 돌아갈 때 튀지 않게).
            // min > max 로 잘못 들어와도 std::clamp 의 전제(lo <= hi)를 지킨다 — 어기면 정의되지
            // 않은 동작이고, libstdc++ 에서는 정책 값과 무관하게 항상 lo 가 나왔다.
            const double fin_lo = std::min(rl_fin_min_deg_, rl_fin_max_deg_);
            const double fin_hi = std::max(rl_fin_min_deg_, rl_fin_max_deg_);
            const double d = std::clamp((double)policy_fin_, fin_lo, fin_hi);
            u_pitch = (float)(d * fin_us_per_deg_);
            err_sum_pitch_ = 0.0f; prev_err_pitch_ = 0.0f;
        } else if (pitch_ol) {
            u_pitch = kp_p_ * target_pitch;
        } else if (rate_used) {
            u_pitch = rate_kp_ * rate_err;
        } else {
            u_pitch = (kp_p_ * err_pitch) + (ki_p_ * err_sum_pitch_) + (kd_p_ * d_pitch);
        }

        // ---- 모터 믹싱 ----
        // 좌우 가슴지느러미 서보를 차동 구동한다:
        //   두 서보를 같은 방향으로 움직이면 -> 피치(상승/하강)
        //   서로 반대 방향으로 움직이면     -> 롤(좌우 기울기)
        //
        // **부호가 두 종류이고 고치는 자리가 다르다 — 섞으면 무한히 헛돈다.**
        //
        //   1) 축 부호 (invert_pitch_ / invert_roll_) — 그 축 **하나만** 뒤집는다.
        //      "피치는 반대인데 롤은 맞다" 는 여기서 고친다.
        //   2) 서보 반전 (servo_rev_*) — 그 **서보 하나만** 뒤집는다.
        //      "우측 지느러미만 반대로 간다" 는 여기서 고친다.
        //
        //   양쪽 서보를 동시에 반전하는 것은 **축 부호를 둘 다 뒤집는 것과 같다** —
        //   피치를 고치려고 좌우를 함께 반전하면 롤이 딸려서 뒤집힌다 (2026-09-04
        //   실기에서 실제로 이 함정에 걸렸다). 축 하나만 문제면 반드시 1) 을 쓴다.
        //
        // 2026-08-26 에는 우측만 반전(true)했는데 **물리 확인 없이 PWM 부호로
        // 추론한** 방향이었고 증상이 그대로였다. 2026-09-04 벤치에서 PID·스틱을
        // 빼고 /motor/output 에 고정 PWM 을 직접 꽂아 눈으로 확인해 정정했다.
        // 부호 판정은 반드시 지느러미를 보고 한다 — PWM 부호로 추론하지 말 것.
        float p_term = invert_pitch_ ? -u_pitch : u_pitch;
        float r_term = invert_roll_  ? -u_roll  : u_roll;
        float d_left  = p_term + r_term;
        float d_right = p_term - r_term;
        if (servo_rev_l_) d_left  = -d_left;
        if (servo_rev_r_) d_right = -d_right;
        motor_output_msg.data[0] = constrain_servo(1500 + d_left);    // 좌 서보
        motor_output_msg.data[1] = constrain_servo(1500 + d_right);   // 우 서보
        motor_output_msg.data[2] = 1500;                              // 요 서보: 중앙 고정 (요 제어 없음, 2026-09-14)
        motor_output_msg.data[3] = active_throttle;                            // 꼬리 BLDC 추진

        if (is_auto_mode_) {
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                "[AUTO] Target: R=%.1f, P=%.1f | Out: M1=%d, M2=%d",
                target_roll, target_pitch, motor_output_msg.data[0], motor_output_msg.data[1]);
        }

        motor_pub_->publish(motor_output_msg);

        // 진단: 그 순간의 게인·개루프 스위치·목표값. 제어에는 쓰이지 않는다.
        // **페일세이프·완전정지로 조기 return 한 경로에서는 발행되지 않는다** — 그 구간의
        // CSV 열에는 직전 값이 남고, 그게 맞다(그때는 PID 가 돌지 않았다는 뜻이므로
        // State/Mode 열로 구분된다).
        std_msgs::msg::Float32MultiArray dbg;
        // 0~3 은 **순서를 바꾸지 말 것** — data_logger_node 가 CSV 69~72열로 읽는다
        // (size()<4 검사 후 인덱스 0~3만 읽으므로 뒤에 덧붙이는 것은 무해하다).
        // 4~6 은 종속 제어 진단 (2026-10-30): 각속도를 실제로 썼는지, 그때 측정
        // 각속도와 각속도오차가 얼마였는지. 튜닝 중 "제동이 걸렸나" 를 로그로
        // 확인하려면 이 셋이 필요하다.
        // 7 은 그 순간의 pitch_rate_kp 다 (2026-11-04; 10-31~11-03 은 kp_pitch_rate[초] 였고
        // 그 로그들은 전부 0 이라 어느 뜻으로 읽어도 "각속도 제어 없음"). 이게 **물에서
        // ros2 param set 으로 바꿔가며 튜닝하는 값**이므로, kp_pitch 를 0 번에 실은 것과
        // 같은 이유로 함께 남겨야 한다. rate_used(4) 는 "쓰였나" 일 뿐 값이 아니다.
        // 8 (2026-11-04): 바깥 루프가 낸 목표 각속도 rate_cmd.
        // 종속 구간의 핀 명령은 [7]×[6] 으로 검산된다 (u_pitch = Rate_kp × Rate_err).
        // 9~12 (2026-11-05): ctrl_src 0 PID / 1 RL / 2 RL→정지, 정책 δ, 정책 나이 ms, 정지 사유 0~7.
        dbg.data = { kp_p_, pitch_ol ? 1.0f : 0.0f, target_pitch, target_roll,
                     rate_used ? 1.0f : 0.0f, pitch_rate_, rate_err,
                     rate_kp_, rate_cmd,
                     rl_active ? 1.0f : 0.0f, policy_fin_, policy_age_ms, 0.0f };
        debug_pub_->publish(dbg);
    }

    // PID 게인 (r=roll, p=pitch). 요 게인은 없다 — 요 제어 없음 (2026-09-14)
    float kp_r_, ki_r_, kd_r_;
    float kp_p_, ki_p_, kd_p_;
    // pitch 각속도 종속 제어 (2026-11-04). 선언 순서 = 생성자 초기화 순서 (-Wreorder, 2026-10-31)
    float kp_p_angle_;            // 바깥 루프: 각도오차 -> 목표각속도 [1/s]
    float rate_kp_;               // 안쪽 루프: 각속도오차 -> 핀 [us/(도/초)]. 물속 튜닝값
    float rate_max_;              // 목표각속도 상한 [도/초]. <= 0 = 제한 없음 (2026-11-23)
    double servo_limit_deg_ = SERVO_LIMIT_DEG_DEF;   // 핀(혼) 한계 [°], (0, 60] (2026-11-23, 상한 11-28)
    float rate_lpf_tau_;          // 각속도 LPF 시간상수 [초]. <=0 이면 필터 끔
    double rate_max_age_;         // 이보다 낡은 각속도는 쓰지 않는다 [초]
    float i_limit_;               // 적분 누산 한계 (안티 와인드업)
    bool servo_rev_l_, servo_rev_r_;                         // 채널별 장착 방향 반전 (요 서보는 고정이라 없음)
    bool invert_pitch_, invert_roll_;                        // 축별 부호 반전 (믹싱 이전)
    bool pitch_open_loop_;                                   // pitch 개루프 (판별 실험용, 2026-10-14)
    bool swap_rc_rp_;                                        // 수동 스틱 롤<->피치 스왑
    bool rc_inv_roll_, rc_inv_pitch_;                        // 수동 스틱 부호 반전 (AUTO 제외)
    int  rc_deadband_, throttle_deadband_;                   // 스틱 데드밴드 [카운트]
    float err_sum_roll_, err_sum_pitch_;                     // I항 누산 상태
    float prev_err_roll_, prev_err_pitch_;                   // D항 계산용 직전 오차
    float robot_roll_, robot_pitch_;                         // 현재 자세(측정값)

    // pitch 종속(각속도) 제어 상태 (2026-10-30). 게인은 위 PID 게인 옆에 선언됨
    float pitch_rate_ = 0.0f;     // LPF 통과 pitch 각속도 [도/초]
    bool  rate_initialized_ = false;
    rclcpp::Time last_rate_time_{0, 0, RCL_STEADY_TIME};   // 시계 종류 = 노드 시계(단조). 다르면 뺄셈이 예외다

    int16_t rc_roll_, rc_pitch_, rc_throttle_;                   // 수동 목표값 (0.1도 / 스틱 raw)
    int16_t auto_roll_, auto_pitch_, auto_throttle_;             // 자동 목표값 (0.1도 / PWM)
    bool    auto_hold_;                                          // /auto/command z — 1 서보 고정(완전 정지)
    bool    auto_rl_;                                            // /auto/command z — 2 RL (2026-11-05)

    // RL 회차 (2026-11-05)
    double fin_us_per_deg_ = 10.0, rl_max_age_ = 0.3, rl_guard_deg_ = 55.0, rl_fin_min_deg_ = -10.0, rl_fin_max_deg_ = 15.0;
    float  policy_fin_ = std::numeric_limits<float>::quiet_NaN();   // 마지막 δ [°]
    bool   policy_stop_ = false;                                    // 정지 요청
    float  policy_seq_ = 0.0f;                                      // 마지막 일련번호
    float  policy_depth_ms_ = std::numeric_limits<float>::quiet_NaN();   // 정책이 쓴 수심 나이 [ms]
    bool   policy_rx_ok_ = false;                                   // 한 번이라도 받았나
    rclcpp::Time policy_rx_time_{0, 0, RCL_STEADY_TIME};            // 마지막 수신 시각
    rclcpp::Time policy_seq_time_{0, 0, RCL_STEADY_TIME};           // 일련번호가 마지막으로 바뀐 시각
    bool   rl_latched_ = false;                                     // 완전 정지 래치 (AUTO 재진입까지)
    int    rl_stop_reason_ = 0;                                     // 0 없음 / 1~7 (머리말)
    bool   prev_auto_mode_ = false;                                 // AUTO 상승 에지 판별
    bool   prev_auto_rl_ = false;                                   // RL 상승 에지 판별 (p0 확정)
    float  rl_p0_ = 0.0f;  bool rl_p0_valid_ = false;               // 기울기 가드 기준
    static constexpr int P0_BUF_N = 100;                            // 1 s @100 Hz
    float  p0_buf_[P0_BUF_N]; int p0_buf_n_ = 0, p0_buf_i_ = 0;

    bool is_auto_mode_;

    int32_t current_rpm_;  // 최신 꼬리 BLDC RPM (추후 surge speed 제어용)

    double failsafe_timeout_;          // 조종기 무수신 허용 시간(초) = rc_failsafe_sec
    static constexpr double RC_FAILSAFE_MIN_SEC = 0.1, RC_FAILSAFE_MAX_SEC = 30.0;
    rclcpp::Time last_valid_rc_time_;  // 마지막으로 정상 조종기 패킷을 받은 시각

    // 감시 (2026-12-04)
    static constexpr double ATT_STALE_SEC      = 0.3;   // 자세가 이보다 오래 안 오면 중립 (30틱분)
    static constexpr double AUTO_CMD_STALE_SEC = 0.3;   // /auto/command 가 이보다 오래 안 오면 수평·추력 정지
    rclcpp::Time node_start_time_{0, 0, RCL_STEADY_TIME};
    rclcpp::Time last_att_time_{0, 0, RCL_STEADY_TIME};       bool att_seen_ = false;
    rclcpp::Time last_auto_cmd_time_{0, 0, RCL_STEADY_TIME};  bool auto_cmd_seen_ = false;
    rclcpp::TimerBase::SharedPtr watchdog_timer_;

    rclcpp::Publisher<std_msgs::msg::UInt16MultiArray>::SharedPtr motor_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr debug_pub_;
    rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr attitude_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr angular_rate_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Quaternion>::SharedPtr rc_cmd_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Quaternion>::SharedPtr auto_cmd_sub_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr rpm_sub_;
    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr policy_sub_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PidControlNode>());
    rclcpp::shutdown();
    return 0;
}
