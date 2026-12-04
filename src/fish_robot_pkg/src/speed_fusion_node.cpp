// speed_fusion_node.cpp — 전진 속도 융합: MPU9250 적분 + 요(yaw) 보정 차압 → 상보 융합 (2026-11-04)
//
//  구독: /auto/state                (Int32)             100·시나리오 + 상태 (0 IDLE / 1 WAIT / 2 RUN)
//        /filtered/attitude         (Vector3)           roll(±5000 모드 인코딩)/pitch/yaw [도], 100 Hz
//        /raw/imu_mpu9250           (Float32MultiArray) [ax ay az gx gy gz T], nRF 칩축, g / 도/초, 100 Hz
//        /raw/imu_6dof              (sensor_msgs/Imu)   nRF 자이로 [도/초, 칩축] — y 가 몸체 yaw 각속도
//        /sensor/pressure_calibrated(Float32MultiArray) [P0 P1 P2] 대기압 영점 뺀 값 [mbar], 압력 샘플마다
//        /sensor/tail_rpm           (Int32)
//        /motor/output              (UInt16MultiArray)  [3] 꼬리 BLDC — >1000 이면 추력 켜짐
//  발행: /filtered/speed_fused      (Float32MultiArray[8]) 아래 F_* 참조. 융합 한 번마다(≈19 Hz) + 상태 변화 때
//
//  **관측 전용** — 어떤 제어 루프도 읽지 않는다. data_logger_node 가 CSV 78~85 열로 적는다.
//
//  ── 무엇을 하나 ───────────────────────────────────────────────────────────────
//  사용자의 오프라인 분석(견인 시험, scripts/fusion/)을 샘플이 도착하는 순서대로 처리하는 인과
//  알고리즘으로 옮긴 것이다. **scripts/fusion/speed_fusion_rt.py 가 이 파일의 파이썬 거울**이고,
//  그 거울은 fixture 와 1e-13 으로 맞는다(Ω·φ 를 오프라인 값으로 고정했을 때). 수식·순서·상수를
//  바꾸려면 거울을 먼저 고치고 fixture 로 대조한 뒤 여기로 옮긴다. 정의 전체는 docs/speed_fusion.md.
//
//    v_press : D = D0 + c0·Ω²  (D0 = 영점·자세 수압차를 뺀 차압, Ω = 몸체 yaw 각속도 진폭 [rad/s])
//              → 직전 1 s 창 평균 → v = sign(D)·sqrt(200|D| / (997·1.9))
//    v_imu   : MPU9250 가속도 → 3.2° 정렬 → 몸체 → EKF 자세로 월드 → 중력·시작 전 바이어스 제거 →
//              적분 + 레버암 속도항 → 출발 수평 전진 방향 투영 → 직전 1 s 창 부호 보존 RMS
//    v_fused : corr += α(v_press − v_imu − corr), α = 1 − e^(−dt/τ), τ 0.25 s, v_press < 0 이면 건너뜀
//
//  ── 오프라인과 다른 점 (실시간이라 어쩔 수 없는 것) ─────────────────────────
//    1) Ω: 구동 전체 사인 피팅 대신 RUN+0.25 s 부터 지금까지의 GY 분산 → Ω² = 2·var. 거울 실측
//       (10-20 두 구동) 압력 속도 차이 0.010~0.015 m/s. Ω 가 준비되기 전(≈0.3 s)엔 압력 보정을
//       못 하므로 그 압력 샘플은 버리고, 첫 융합 출력은 RUN+1.3 s 쯤 나온다.
//    2) 위상항(c1·cos2φ + c2·sin2φ): φ 온라인 추정이 미검증이라 **없음**. 오프라인 거울 실측에서
//       켜고 끄고 차이 ≤ 0.0016 m/s.
//    3) 레버암 SG 필터(11점 중심형) 때문에 v_imu 격자는 6점(60 ms) 뒤에 확정된다 → 융합 출력도
//       그만큼 늦다. 기록용이라 문제없다.
//    4) MANUAL 에는 출발점(정지)이 없다 → AUTO WAIT→RUN 에서만 돈다. RUN 이 끝나도 격자는
//       1 s 더 이어 가고(오프라인 stop = duration + 1), 그 뒤 초기화.
//
//  ── 좌표·부호 ─────────────────────────────────────────────────────────────────
//    MPU 가속도는 드라이버가 이미 nRF 칩축으로 돌려 보낸다. 칩→몸체 FLU 는 (−z, −x, +y)
//    (CLAUDE.md R = [0 0 −1; −1 0 0; 0 1 0]). 그 위에 견인 시험 정렬행렬 mpu_to_xiao_flu(3.20°).
//    EKF (yaw, pitch, roll) 는 **부호 변환 없이** ZYX(intrinsic) 오일러로 회전행렬을 만든다 —
//    오프라인이 그렇게 했고 그 결과가 영상과 맞았다 (pitch + = 기수 아래인 채로).
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/u_int16_multi_array.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <limits>
#include <stdexcept>
#include <vector>

namespace {

using V3 = std::array<double, 3>;
using M3 = std::array<V3, 3>;

constexpr double G_ACC = 9.80665;
constexpr double RHO = 997.0;
constexpr double PRESS_FACTOR = 200.0 / (RHO * 1.9);   // v = sign(D)·sqrt(PRESS_FACTOR·|D|)  (speed_k = 1/√1.9)
constexpr double GRID_DT = 0.01;
const double NaN = std::numeric_limits<double>::quiet_NaN();

// Savitzky–Golay 11점 2차 평활 계수: h_i = (267 − 15 i²)/1287, i = −5..5
inline double sg11(int i) { return (267.0 - 15.0 * i * i) / 1287.0; }

inline V3 operator+(const V3& a, const V3& b) { return {a[0] + b[0], a[1] + b[1], a[2] + b[2]}; }
inline V3 operator-(const V3& a, const V3& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
inline V3 operator*(double s, const V3& a) { return {s * a[0], s * a[1], s * a[2]}; }
inline double dot(const V3& a, const V3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
inline V3 cross(const V3& a, const V3& b) {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
inline double norm(const V3& a) { return std::sqrt(dot(a, a)); }
inline V3 mul(const M3& m, const V3& v) { return {dot(m[0], v), dot(m[1], v), dot(m[2], v)}; }
// Rᵀ·S
inline M3 mulTT(const M3& r, const M3& s) {
    M3 o{};
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) {
            double acc = 0.0;
            for (int k = 0; k < 3; k++) acc += r[k][i] * s[k][j];
            o[i][j] = acc;
        }
    return o;
}

// scipy Rotation.from_euler('ZYX', [yaw, pitch, roll]) 와 같은 행렬 (몸체→월드). 라디안.
M3 rot_zyx(double yaw, double pitch, double roll) {
    const double cy = std::cos(yaw), sy = std::sin(yaw), cp = std::cos(pitch), sp = std::sin(pitch),
                 cr = std::cos(roll), sr = std::sin(roll);
    return {V3{cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr},
            V3{sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr},
            V3{-sp, cp * sr, cp * cr}};
}

// scipy Rotation.from_matrix(m).as_rotvec() 과 같은 값 (쿼터니언 경유, 작은 각 급수 포함)
V3 rotvec_from_matrix(const M3& m) {
    const double d[3] = {m[0][0], m[1][1], m[2][2]};
    const double tr = d[0] + d[1] + d[2];
    double q[4];
    if (tr > 0.0) {
        q[3] = 1.0 + tr; q[0] = m[2][1] - m[1][2]; q[1] = m[0][2] - m[2][0]; q[2] = m[1][0] - m[0][1];
    } else {
        int i = 0;
        if (d[1] > d[i]) i = 1;
        if (d[2] > d[i]) i = 2;
        const int j = (i + 1) % 3, k = (j + 1) % 3;
        q[i] = 1.0 - tr + 2.0 * m[i][i]; q[j] = m[j][i] + m[i][j]; q[k] = m[k][i] + m[i][k]; q[3] = m[k][j] - m[j][k];
    }
    const double qn = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    for (double& x : q) x /= qn;
    if (q[3] < 0.0) for (double& x : q) x = -x;
    const double n = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2]);
    const double angle = 2.0 * std::atan2(n, q[3]);
    const double scale = (angle <= 1e-3) ? (2.0 + angle * angle / 12.0 + 7.0 * std::pow(angle, 4) / 2880.0)
                                         : angle / std::sin(angle / 2.0);
    return {scale * q[0], scale * q[1], scale * q[2]};
}

template <typename T> double median_of(std::vector<T> v) {
    const size_t n = v.size(); if (n == 0) return NaN;
    std::nth_element(v.begin(), v.begin() + n / 2, v.end());
    const double hi = v[n / 2];
    if (n % 2) return hi;
    std::nth_element(v.begin(), v.begin() + n / 2 - 1, v.end());
    return (hi + v[n / 2 - 1]) / 2.0;
}

// verify_fusion_replay.window_integrals 와 동일: 구간선형 샘플의 ∫v, ∫v² (창 [end−1, end])
bool window_integrals(const std::vector<double>& ts, const std::vector<double>& vs, double end,
                      double& signed_int, double& square_int, double width = 1.0) {
    const double start = end - width;
    if (ts.size() < 2 || start < ts.front() - 1e-8 || end > ts.back() + 1e-8) return false;
    long double si = 0.0L, sq = 0.0L;
    for (size_t k = 0; k + 1 < ts.size(); k++) {
        const double left = ts[k], right = ts[k + 1], a = vs[k], b = vs[k + 1];
        const double lo = std::max(start, left), hi = std::min(end, right);
        if (hi <= lo) continue;
        const double slope = (b - a) / (right - left);
        const double x = a + slope * (lo - left), y = a + slope * (hi - left);
        si += (long double)((hi - lo) * (x + y) / 2.0);
        sq += (long double)((hi - lo) * (x * x + x * y + y * y) / 3.0);
    }
    signed_int = (double)si; square_int = (double)sq;
    return true;
}
inline double sgn(double v) { return (v > 0.0) - (v < 0.0); }

struct Sample { double t; V3 v; };

// 시간순 버퍼의 선형보간. 양쪽 샘플이 있어야 true.
bool interp(const std::deque<Sample>& buf, double t, V3& out) {
    if (buf.size() < 2 || buf.back().t < t || buf.front().t > t) return false;
    size_t lo = 0, hi = buf.size() - 1;
    while (hi - lo > 1) { const size_t mid = (lo + hi) / 2; if (buf[mid].t <= t) lo = mid; else hi = mid; }
    const Sample& a = buf[lo]; const Sample& b = buf[hi];
    if (b.t == a.t) { out = a.v; return true; }
    const double w = (t - a.t) / (b.t - a.t);
    out = a.v + w * (b.v - a.v);
    return true;
}

}  // namespace

class SpeedFusionNode : public rclcpp::Node {
public:
    // 노드 시계 = 단조 시계 (2026-12-04). now_s() 는 버퍼 정리·보간·격자에 **차이로만** 쓰인다.
    // 벽시계면 NTP 가 시계를 건너뛸 때 버퍼가 통째로 어긋난다 (pid_control_node 머리 주석 참조).
    SpeedFusionNode() : Node("speed_fusion_node", rclcpp::NodeOptions().clock_type(RCL_STEADY_TIME)) {
        // ── 견인 시험 분석의 상수 (scripts/fusion/rebuild_metadata.json, fusion_replay_fixture.json) ──
        coeff_[0] = declare_parameter<double>("coeff_mean", 0.31902275883923165);
        coeff_[1] = declare_parameter<double>("coeff_cos",  0.16771901444801382);   // 위상항 — 현재 미사용
        coeff_[2] = declare_parameter<double>("coeff_sin",  0.23900905162874841);   // 위상항 — 현재 미사용
        tau_         = declare_parameter<double>("tau_s", 0.25);
        nominal_dt_  = declare_parameter<double>("nominal_dt_s", 0.05);
        omega_skip_  = declare_parameter<double>("omega_skip_s", 0.25);
        group_gap_   = declare_parameter<double>("group_gap_s", 0.151);
        epilogue_    = declare_parameter<double>("epilogue_s", 1.0);
        max_run_     = declare_parameter<double>("max_run_s", 60.0);
        require_rpm_ = declare_parameter<bool>("require_rpm", true);
        const auto R = declare_parameter<std::vector<double>>("mpu_to_xiao_flu",
            {0.9990134786273459, 0.01136294778158796, -0.04292962774824161,
             -0.009905812480903217, 0.9993726050326297, 0.03400398784538239,
             0.04328907945409411, -0.03354518934226838, 0.9984992618284747});
        const auto rl = declare_parameter<std::vector<double>>("mpu_to_xiao_position_flu_m",
            {-0.03458756550000001, -0.0014929401000000001, 0.015074401200000004});
        const auto dl = declare_parameter<std::vector<double>>("pressure_sensor_delta_flu_m",
            {0.17681519337983, -1.0674794675e-07, -1.4635775e-07});
        if (R.size() != 9 || rl.size() != 3 || dl.size() != 3)
            throw std::runtime_error("[SpeedFusion] mpu_to_xiao_flu(9)/position(3)/delta(3) 길이 오류");
        for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) R_align_[i][j] = R[i * 3 + j];
        r_lever_ = {rl[0], rl[1], rl[2]}; delta_ = {dl[0], dl[1], dl[2]};

        pub_ = create_publisher<std_msgs::msg::Float32MultiArray>("/filtered/speed_fused", 10);
        auto qos = rclcpp::QoS(10);
        state_sub_ = create_subscription<std_msgs::msg::Int32>("/auto/state", qos,
            [this](std_msgs::msg::Int32::SharedPtr m) { on_state(m->data % 100); });
        att_sub_ = create_subscription<geometry_msgs::msg::Vector3>("/filtered/attitude", qos,
            [this](geometry_msgs::msg::Vector3::SharedPtr m) { on_attitude(*m); });
        mpu_sub_ = create_subscription<std_msgs::msg::Float32MultiArray>("/raw/imu_mpu9250", qos,
            [this](std_msgs::msg::Float32MultiArray::SharedPtr m) { on_mpu(*m); });
        imu_sub_ = create_subscription<sensor_msgs::msg::Imu>("/raw/imu_6dof", qos,
            [this](sensor_msgs::msg::Imu::SharedPtr m) { on_gyro(m->angular_velocity.y); });
        press_sub_ = create_subscription<std_msgs::msg::Float32MultiArray>("/sensor/pressure_calibrated", qos,
            [this](std_msgs::msg::Float32MultiArray::SharedPtr m) { on_pressure(*m); });
        rpm_sub_ = create_subscription<std_msgs::msg::Int32>("/sensor/tail_rpm", qos,
            [this](std_msgs::msg::Int32::SharedPtr m) { rpm_on_ = m->data > 0; have_rpm_ = true; });
        motor_sub_ = create_subscription<std_msgs::msg::UInt16MultiArray>("/motor/output", qos,
            [this](std_msgs::msg::UInt16MultiArray::SharedPtr m) { if (m->data.size() >= 4) thrust_on_ = m->data[3] > 1000; });

        RCLCPP_INFO(get_logger(), "[SpeedFusion] 전진 속도 융합 켜짐 — c0=%.4f, τ=%.2f s, Ω skip %.2f s, 정렬 3.2°, 레버암 (%.1f, %.1f, %.1f) cm. "
                    "AUTO WAIT→RUN 에서만 출력, 위상항 없음 (docs/speed_fusion.md)",
                    coeff_[0], tau_, omega_skip_, r_lever_[0] * 100, r_lever_[1] * 100, r_lever_[2] * 100);
        reset_run();
        publish(0);
    }

private:
    enum { F_T = 0, F_V_IMU, F_V_PRESS, F_V_FUSED, F_D_MEAN, F_OMEGA2, F_STATE, F_V_IMU_INST, F_LEN };
    // F_STATE: 0 비활성 / 1 WAIT 재료 수집 / 2 RUN(아직 출력 전) / 3 RUN 출력 중 / 4 에필로그(RUN 끝, 격자만)

    double now_s() { return this->now().seconds(); }

    void reset_run() {
        t0_ = NaN; t_end_ = NaN; have_zero_ = false; have_heading_ = false; kz_ = -1; next_k_ = 0;
        grid_t_.clear(); grid_R_.clear(); grid_body_.clear(); vel_.clear(); offset_raw_.clear(); vimu_.clear();
        gy2_n_ = 0; gy2_sum_ = 0.0; gy2_sq_ = 0.0;
        group_t_.clear(); group_d_.clear(); pending_.clear();
        corr_ = 0.0; prev_te_ = NaN; dense_break_ = false; produced_ = false;
    }

    // ── 입력 ──
    void on_state(int state) {
        if (state == state_) return;                      // 100 Hz 로 오므로 변화 때만
        const double t = now_s();
        if (state == 2) {
            start_run(t);
        } else if (state_ == 2) {
            t_end_ = t;                                   // RUN 끝 — 격자는 epilogue 만큼 더 간다
            publish(std::isnan(t0_) ? 0 : 4);
        } else if (state == 1 && std::isnan(t0_)) {
            publish(1);
        }
        state_ = state;
    }

    void on_attitude(const geometry_msgs::msg::Vector3& m) {
        const double t = now_s();
        double roll = m.x;
        if (std::abs(roll) > 2500.0) roll -= (roll > 0 ? 5000.0 : -5000.0);   // ±5000 AUTO 인코딩 (CLAUDE.md 규칙 1)
        if (!std::isfinite(roll) || !std::isfinite(m.y) || !std::isfinite(m.z)) return;
        V3 a = {m.z * M_PI / 180.0, m.y * M_PI / 180.0, roll * M_PI / 180.0};   // (yaw, pitch, roll)
        if (have_unwrap_) {                                   // np.unwrap 과 같은 연속화
            for (int i = 0; i < 3; i++) {
                double d = a[i] - prev_unwrapped_[i];
                d = std::fmod(d + M_PI, 2 * M_PI); if (d < 0) d += 2 * M_PI;
                a[i] = prev_unwrapped_[i] + d - M_PI;
            }
        }
        prev_unwrapped_ = a; have_unwrap_ = true;
        att_buf_.push_back({t, a}); trim(att_buf_, t);
        tick(t);
    }

    void on_mpu(const std_msgs::msg::Float32MultiArray& m) {
        if (m.data.size() < 3) return;
        const double t = now_s();
        const double ax = m.data[0], ay = m.data[1], az = m.data[2];
        if (!std::isfinite(ax) || !std::isfinite(ay) || !std::isfinite(az)) return;
        const V3 flu = {-az * G_ACC, -ax * G_ACC, ay * G_ACC};     // 칩→FLU (−z, −x, +y)
        acc_buf_.push_back({t, mul(R_align_, flu)}); trim(acc_buf_, t);
        tick(t);
    }

    void on_gyro(double gy_deg_s) {
        if (state_ != 2 || std::isnan(t0_) || !std::isfinite(gy_deg_s)) return;
        if (now_s() < t0_ + omega_skip_) return;
        const double g = gy_deg_s * M_PI / 180.0;
        gy2_n_++; gy2_sum_ += g; gy2_sq_ += g * g;
    }

    bool omega2(double& out) const {
        if (gy2_n_ < 2) return false;
        const double mean = gy2_sum_ / gy2_n_;
        out = 2.0 * (gy2_sq_ / gy2_n_ - mean * mean);
        return true;
    }

    double hydro_of(double pitch, double roll) const {
        const V3 up = {-std::sin(pitch), std::sin(roll) * std::cos(pitch), std::cos(roll) * std::cos(pitch)};
        return -RHO * G_ACC / 100.0 * dot(up, delta_);
    }

    void on_pressure(const std_msgs::msg::Float32MultiArray& m) {
        if (m.data.size() < 3) return;
        const double t = now_s();
        const double p0 = m.data[0], p1 = m.data[1], p2 = m.data[2];
        const bool finite = std::isfinite(p0) && std::isfinite(p1) && std::isfinite(p2);
        if (att_buf_.empty()) return;
        const V3& a = att_buf_.back().v;                     // 이 압력 샘플 시각의 자세 (오프라인: 같은 행의 Pitch/Roll)
        const double hydro = hydro_of(a[1], a[2]);
        const bool rpm_on = have_rpm_ ? rpm_on_ : true;
        if (state_ != 2) {
            if (!thrust_on_ && !rpm_on_ && finite) {
                pre_press_.push_back({t, {p0, p1, p2}, hydro});
                while (!pre_press_.empty() && t - pre_press_.front().t > 1.5) pre_press_.pop_front();
            }
            return;
        }
        if (!have_zero_) return;
        // 밀집 조건: 추력·RPM·자세 신선, 잠김(옆 포트 > 3 mbar). 깨지면 그룹을 끊는다
        const bool wet = std::min({p0, p1, p2}) > 2.0 && (p1 + p2) / 2.0 > 3.0;
        const bool att_fresh = (t - att_buf_.back().t) < 0.2;
        const bool dense = thrust_on_ && (require_rpm_ ? rpm_on : true) && att_fresh;
        if (!(wet && dense && finite)) { dense_break_ = true; return; }
        const double z0 = p0 - zero_[0], z1 = p1 - zero_[1], z2 = p2 - zero_[2];
        const double d0 = z0 - (z1 + z2) / 2.0 - (hydro - hydro_pre_);
        double om2;
        if (!omega2(om2)) { dense_break_ = true; return; }  // Ω 준비 전 — 보정 못 함
        const double D = d0 + coeff_[0] * om2;
        if (!group_t_.empty() && (t - group_t_.back() > group_gap_ || dense_break_)) { group_t_.clear(); group_d_.clear(); }
        dense_break_ = false;
        group_t_.push_back(t); group_d_.push_back(D);
        pending_.push_back(t);
        tick(t);
    }

    // ── 내부 ──
    static void trim(std::deque<Sample>& buf, double t, double keep = 0.8) {
        while (buf.size() > 2 && t - buf.front().t > keep) buf.pop_front();
    }

    void start_run(double t) {
        reset_run();
        t0_ = t;
        std::vector<double> z0, z1, z2, hy;
        for (const auto& s : pre_press_)
            if (t - 1.0 <= s.t && s.t < t) { z0.push_back(s.p[0]); z1.push_back(s.p[1]); z2.push_back(s.p[2]); hy.push_back(s.hydro); }
        if (z0.size() < 3 || att_buf_.size() < 10 || acc_buf_.size() < 10) {
            RCLCPP_WARN(get_logger(), "[SpeedFusion] RUN 시작인데 재료 부족 (시작 전 1 s 압력 %zu개, 자세 %zu, MPU %zu) -> 이 구동은 NaN",
                        z0.size(), att_buf_.size(), acc_buf_.size());
            publish(2);
            return;
        }
        zero_ = {median_of(z0), median_of(z1), median_of(z2)}; hydro_pre_ = median_of(hy); have_zero_ = true;
        const double first = std::max(att_buf_.front().t, acc_buf_.front().t) - t;
        next_k_ = (int)std::ceil(std::max(first, -0.52) * 100.0 - 1e-7);
        RCLCPP_INFO(get_logger(), "[SpeedFusion] RUN 시작 — 영점 (%.3f, %.3f, %.3f) mbar (%zu샘플), 격자 k0=%d",
                    zero_[0], zero_[1], zero_[2], z0.size(), next_k_);
        publish(2);
    }

    void tick(double t) {
        if (std::isnan(t0_)) return;
        if ((!std::isnan(t_end_) && t > t_end_ + epilogue_) || t > t0_ + max_run_) {
            // max_run 을 넘겨 끊는 경우는 알린다 — 지속 시나리오(static)가 이 시간을 넘으면 그 뒤
            // 융합 열이 NaN 이 되는데 예전에는 흔적이 없었다. reset_run() 이 t0_ 를 비우므로 회차당 한 번이다.
            if (t > t0_ + max_run_)
                RCLCPP_WARN(this->get_logger(),
                    "[SpeedFusion] 주행이 max_run %.0f초를 넘어 융합을 끝냅니다 — 이 회차의 남은 구간은 NaN 입니다.", max_run_);
            reset_run(); publish(0); return;
        }
        if (have_zero_) { advance_grid(); drain_pending(); }
    }

    void advance_grid() {
        while (true) {
            const double tk = t0_ + next_k_ * GRID_DT;
            V3 att, acc;
            if (!interp(att_buf_, tk, att) || !interp(acc_buf_, tk, acc)) break;
            const M3 R = rot_zyx(att[0], att[1], att[2]);
            grid_t_.push_back(next_k_ * GRID_DT); grid_R_.push_back(R);
            grid_body_.push_back(acc - G_ACC * R[2]);
            if (kz_ < 0 && next_k_ >= 0) kz_ = (int)grid_t_.size() - 1;
            next_k_++;
            finalize_grid();
        }
    }

    void finalize_grid() {
        const int n = (int)grid_t_.size();
        if (!have_heading_) {
            // 시작 전 −0.45~−0.10 s 가 모두 들어왔을 때 바이어스·전진 방향 확정
            if (grid_t_.back() < -0.10 - 1e-9) return;
            std::vector<double> bx, by, bz, ay, ap, ar;
            for (int i = 0; i < n; i++) {
                const double tg = grid_t_[i];
                if (tg < -0.45 - 1e-9 || tg > -0.10 + 1e-9) continue;
                bx.push_back(grid_body_[i][0]); by.push_back(grid_body_[i][1]); bz.push_back(grid_body_[i][2]);
                V3 a; if (!interp(att_buf_, t0_ + tg, a)) return;
                ay.push_back(a[0]); ap.push_back(a[1]); ar.push_back(a[2]);
            }
            if (bx.empty()) return;
            bias_ = {median_of(bx), median_of(by), median_of(bz)};
            const M3 R0 = rot_zyx(median_of(ay), median_of(ap), median_of(ar));
            V3 h = mul(R0, V3{1.0, 0.0, 0.0}); h[2] = 0.0; heading_ = (1.0 / norm(h)) * h;
            have_heading_ = true;
        }
        if (kz_ < 0) return;
        // 레버암 항 L_j = R_j (w_j × r), w_j = (wmid[j−1]+wmid[j])/2, wmid[j] = rotvec(R_jᵀ R_{j+1})/0.01.
        // 중심형 SG(±5) 에 w_{k+5} 가 필요하므로 R_{k+6} 가 있어야 격자 k 가 확정된다.
        while (true) {
            const int k = kz_ + (int)vimu_.size();
            if (k + 6 >= n) break;
            while ((int)offset_raw_.size() < k + 6) offset_raw_.push_back(lever_L((int)offset_raw_.size()));
            double offv[3];
            if (k - 5 < 0) {
                const V3 o = sg_edge(k); offv[0] = o[0]; offv[1] = o[1]; offv[2] = o[2];
            } else {
                for (int c = 0; c < 3; c++) { double s = 0.0; for (int i = -5; i <= 5; i++) s += sg11(i) * offset_raw_[k + i][c]; offv[c] = s; }
            }
            const V3 off = {offv[0], offv[1], offv[2]};
            if (k == kz_) {
                vel_.push_back({0.0, 0.0, 0.0}); off0_ = off;
            } else {
                const V3 a0 = mul(grid_R_[k - 1], grid_body_[k - 1] - bias_);
                const V3 a1 = mul(grid_R_[k], grid_body_[k] - bias_);
                vel_.push_back(vel_.back() + (GRID_DT / 2.0) * (a0 + a1));
            }
            const V3 v = vel_.back() + (off - off0_);
            vimu_.push_back(dot(v, heading_));
        }
    }

    V3 wmid(int j) const { return (1.0 / GRID_DT) * rotvec_from_matrix(mulTT(grid_R_[j], grid_R_[j + 1])); }
    V3 lever_L(int j) const {
        const V3 w = (j == 0) ? wmid(0) : 0.5 * (wmid(j - 1) + wmid(j));
        return mul(grid_R_[j], cross(w, r_lever_));
    }
    // 격자 앞쪽 가장자리 (k<5): scipy savgol mode='interp' 와 같게 첫 11점에 2차 다항을 맞춰 평가
    V3 sg_edge(int k) const {
        V3 out{};
        for (int c = 0; c < 3; c++) {
            // 정규방정식 (11점, x = 0..10)
            double s0 = 11, s1 = 55, s2 = 385, s3 = 3025, s4 = 25333, b0 = 0, b1 = 0, b2 = 0;
            for (int x = 0; x < 11; x++) { const double y = offset_raw_[x][c]; b0 += y; b1 += x * y; b2 += x * x * y; }
            // 3x3 풀이 (크래머)
            const double A[3][3] = {{s0, s1, s2}, {s1, s2, s3}, {s2, s3, s4}};
            const double B[3] = {b0, b1, b2};
            auto det3 = [](const double m[3][3]) {
                return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
            };
            const double D = det3(A); double cc[3];
            for (int i = 0; i < 3; i++) { double Mi[3][3]; for (int r = 0; r < 3; r++) for (int q = 0; q < 3; q++) Mi[r][q] = (q == i) ? B[r] : A[r][q]; cc[i] = det3(Mi) / D; }
            out[c] = cc[0] + cc[1] * k + cc[2] * k * k;
        }
        return out;
    }

    void drain_pending() {
        // pending_ 이 비었으면 할 일이 없다 — 예전에는 그래도 호출마다(초당 약 220회) 아래 ts 벡터를
        // 새로 만들어 채웠다(60초 주행 끝 무렵 호출당 6000개). 결과는 같다.
        if (kz_ < 0 || vimu_.empty() || pending_.empty()) return;
        std::vector<double> ts(vimu_.size());
        for (size_t i = 0; i < vimu_.size(); i++) ts[i] = grid_t_[kz_ + i];
        while (!pending_.empty()) {
            const double t = pending_.front(); const double te = t - t0_;
            if (ts.back() + 1e-9 < te) break;
            pending_.pop_front();
            if (group_t_.empty()) continue;
            std::vector<double> gt(group_t_.size()), gd(group_d_.begin(), group_d_.end());
            for (size_t i = 0; i < group_t_.size(); i++) gt[i] = group_t_[i] - t0_;
            if (te - gt.front() < 1.0 - 1e-8 || te < 1.0 - 1e-8) continue;
            double I, Q, Id, Qd;
            if (!window_integrals(ts, vimu_, te, I, Q) || !window_integrals(gt, gd, te, Id, Qd)) continue;
            const double imu = sgn(I) * std::sqrt(std::max(0.0, Q));
            const double d = Id;
            const double p = sgn(d) * std::sqrt(PRESS_FACTOR * std::abs(d));
            const double dt = std::isnan(prev_te_) ? nominal_dt_ : std::min(2.0 * nominal_dt_, std::max(0.0, te - prev_te_));
            if (p >= 0.0) corr_ += (-std::expm1(-dt / tau_)) * (p - imu - corr_);
            prev_te_ = te;
            double om2 = NaN; omega2(om2);
            last_ = {te, imu, p, imu + corr_, d, om2};
            produced_ = true;
            publish(3);
        }
    }

    void publish(int st) {
        auto m = std_msgs::msg::Float32MultiArray();
        m.data.assign(F_LEN, (float)NaN);
        if (st == 3 || (st == 4 && produced_)) {
            m.data[F_T] = (float)last_[0]; m.data[F_V_IMU] = (float)last_[1]; m.data[F_V_PRESS] = (float)last_[2];
            m.data[F_V_FUSED] = (float)last_[3]; m.data[F_D_MEAN] = (float)last_[4]; m.data[F_OMEGA2] = (float)last_[5];
        }
        if (!vimu_.empty()) m.data[F_V_IMU_INST] = (float)vimu_.back();
        m.data[F_STATE] = (float)st;
        pub_->publish(m);
    }

    // 파라미터
    double coeff_[3]; double tau_, nominal_dt_, omega_skip_, group_gap_, epilogue_, max_run_; bool require_rpm_;
    M3 R_align_{}; V3 r_lever_{}, delta_{};
    // 외부 상태
    int state_ = 0; bool thrust_on_ = false, rpm_on_ = false, have_rpm_ = false;
    std::deque<Sample> att_buf_, acc_buf_;
    V3 prev_unwrapped_{}; bool have_unwrap_ = false;
    struct PrePress { double t; V3 p; double hydro; };
    std::deque<PrePress> pre_press_;
    // 구동 상태
    double t0_ = NaN, t_end_ = NaN; bool have_zero_ = false, have_heading_ = false;
    V3 zero_{}, bias_{}, heading_{}, off0_{}; double hydro_pre_ = 0.0;
    int kz_ = -1, next_k_ = 0;
    std::vector<double> grid_t_; std::vector<M3> grid_R_; std::vector<V3> grid_body_, vel_, offset_raw_; std::vector<double> vimu_;
    long gy2_n_ = 0; double gy2_sum_ = 0.0, gy2_sq_ = 0.0;
    std::deque<double> group_t_, group_d_, pending_;
    double corr_ = 0.0, prev_te_ = NaN; bool dense_break_ = false, produced_ = false;
    std::array<double, 6> last_{};
    // ROS
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr pub_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr state_sub_, rpm_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr att_sub_;
    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr mpu_sub_, press_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<std_msgs::msg::UInt16MultiArray>::SharedPtr motor_sub_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SpeedFusionNode>());
    rclcpp::shutdown();
    return 0;
}
