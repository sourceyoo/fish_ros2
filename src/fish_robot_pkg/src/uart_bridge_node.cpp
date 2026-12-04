// =============================================================================
//  uart_bridge_node.cpp
//
//  역할 : 라즈베리파이(ROS2) <-> nRF52840(MCU) 사이의 하드웨어 UART 브릿지
//
//   [수신] nRF52840 --(SensorPacket, 46B)--> /raw/imu_6dof, /rc/command, /rc/status
//   [송신] /motor/output --(MotorPacket, 10B)--> nRF52840
//
//  통신 스펙 : /dev/ttyAMA0, 115200bps, 8N1, 흐름제어 없음(raw 모드)
//  수신      : **전용 스레드**가 poll() 로 바이트 도착을 기다렸다가, 패킷이 완성되는 즉시
//              파싱 -> 토픽 발행한다 (2026-12-04, 아래 "수신 구조").
//  송신      : /motor/output 콜백이 들어올 때마다 즉시 이벤트 방식으로 처리
//
//  ── 수신 구조 (2026-12-04: 100Hz 타이머 폴링 -> 도착 구동 스레드) ─────────────
//  예전에는 Pi 의 10ms 타이머가 커널 버퍼를 긁었다. nRF 도 자기 시계로 100Hz 를 보내므로
//  **서로 다른 두 100Hz 시계**가 맞물렸고, 그 결과가 셋이었다:
//    1) 패킷이 커널 버퍼에서 다음 틱을 기다린다 — 0~10ms(평균 5ms)의 지연이 IMU->EKF->PID
//       제어 경로 맨 앞에 매번 얹혔고, 스탬프(도착 시각)에도 그만큼의 지터가 실렸다.
//    2) 두 시계가 어긋나는 순간 한 틱에 패킷이 0개, 다음 틱에 2개가 들어온다. 그때 "마지막
//       패킷만 발행" 이라 **앞 패킷이 흔적 없이 버려졌다.** 2026-12-04 실측(60초): 수신
//       99.75Hz, 17ms 초과 간격 12회, 덮어씀 누적 약 19회/분 — IMU 표본의 0.25% 가 사라지고
//       그때마다 20ms 공백이 생겼다. 버튼 틱(1틱=10ms 가정)도 같이 빠졌다.
//    3) 타이머가 밀리면(10-29 의 50~123ms 사건) 쌓인 패킷 중 마지막 하나만 살아남았다.
//  지금은 바이트가 도착하면 커널이 이 스레드를 깨운다. 패킷은 완성되는 대로 **하나도 버리지
//  않고** 발행하고, 스탬프는 여전히 this->now() = Pi 도착 시각이다(의미 불변, 지터만 준다).
//  스레드가 밀려 패킷 여러 개가 한꺼번에 읽히면 전부 발행하되 그 횟수를 센다 — 이것이
//  docs/imu_loss_hunt.md 가 찾던 "Pi 가 늦게 읽음" 의 직접 증거다(nRF 가 안 보낸 경우는
//  몰려 읽히지 않고 무수신 경고로 따로 찍힌다).
//  ※ 발행은 수신 스레드에서 한다. rclcpp 의 publish() 는 스레드 안전하고, 이 세 퍼블리셔는
//    이 스레드만 쓴다. 송신(motor_callback)은 executor 스레드에서 같은 fd 에 write() 하는데,
//    read()/write() 는 방향이 달라 락이 필요 없다.
// =============================================================================

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>
#include <std_msgs/msg/u_int16_multi_array.hpp>

#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>   // open/read/write/close
#include <fcntl.h>    // O_RDWR, O_NOCTTY, O_NDELAY
#include <termios.h>  // termios 시리얼 설정 구조체
#include <poll.h>     // poll() — 수신 스레드가 바이트 도착을 기다린다
#include <cmath>
#include <atomic>
#include <thread>
#include <chrono>
#include <algorithm>

#define UART_PORT "/dev/ttyAMA0"  // 라즈베리파이 PL011 하드웨어 UART (미니 UART 아님)
#define BAUDRATE B115200

// --- nRF52840 통신용 수신 데이터 구조체 (46바이트) ---
// __attribute__((packed)) : 구조체 패딩을 제거해서 MCU가 보낸 바이트 스트림과
//                           메모리 레이아웃을 1:1로 일치시킨다. (memcpy 파싱의 전제 조건)
// 바이트 배치 : 헤더2 + float6(24) + int16 4개(8) + uint8 2개(2) + float2(8) + int8(1) + 체크섬(1) = 46B
typedef struct __attribute__((packed)) {
    uint8_t header1;      // 0xBB  <- 패킷 시작 동기화 바이트 1
    uint8_t header2;      // 0xCC  <- 패킷 시작 동기화 바이트 2
    // ※ 단위 주의: ROS 표준(REP-103)은 m/s^2 / rad/s 지만 nRF 펌웨어는 g / deg/s 로 보낸다.
    //    (실측 정지 시 az≈1.028 -> m/s^2였다면 9.81. state_estimation_node가 자이로에
    //     M_PI/180을 곱해 쓰는 것도 deg/s 입력임을 뒷받침한다.)
    //    이 노드는 단위 변환 없이 그대로 발행하므로, 구독자는 g / deg/s 로 해석해야 한다.
    float ax; float ay; float az;                          // 가속도 3축 [g]
    float gx; float gy; float gz;                          // 각속도 3축 [deg/s]
    int16_t roll; int16_t pitch; int16_t yaw; int16_t throttle;  // 조종기 스틱 raw 값
    uint8_t btn1; uint8_t btn2;                            // 조종기 버튼 상태
    float vbat1;          // 배터리 1 전압 [V]
    float vbat2;          // 배터리 2 전압 [V]
    int8_t rssi;          // 무선 수신 감도 [dBm]
    uint8_t checksum;     // 헤더 2바이트를 제외한 본문의 XOR 누산값
} SensorPacket;

// --- nRF52840 통신용 송신 데이터 구조체 (10바이트) ---
// 헤더(1) + uint16 모터 4채널(8) + 체크섬(1) = 10B
typedef struct __attribute__((packed)) {
    uint8_t header;       // 0xAA  <- 송신 패킷 시작 바이트
    uint16_t motor1;      // 모터 PWM/스로틀 명령 (리틀 엔디안으로 그대로 전송)
    uint16_t motor2;
    uint16_t motor3;
    uint16_t motor4;
    uint8_t checksum;     // 헤더를 제외한 본문의 단순 덧셈(SUM) 누산값
} MotorPacket;

class UartBridgeNode : public rclcpp::Node {
public:
    UartBridgeNode() : Node("uart_bridge_node"), uart_fd_(-1) {
        RCLCPP_INFO(this->get_logger(), "=== [UART Bridge] 노드 초기화 시작 ===");

        // 하드웨어 UART 포트 활성화
        // 포트를 못 열면 브릿지가 아무 일도 할 수 없으므로 즉시 노드 종료
        if (init_uart() < 0) {
            RCLCPP_ERROR(this->get_logger(), "UART 하드웨어 포트(%s) 활성화 실패!", UART_PORT);
            rclcpp::shutdown();
            return;
        }

        // ROS2 퍼블리셔 등록
        imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("/raw/imu_6dof", 10);        // 6축 IMU 원시값
        rc_cmd_pub_ = this->create_publisher<geometry_msgs::msg::Quaternion>("/rc/command", 10); // 조종기 스틱 4채널
        rc_status_pub = this->create_publisher<std_msgs::msg::Int32MultiArray>("/rc/status", 10); // 버튼/배터리/RSSI

        // ROS2 서브스크라이버 등록 (최종 제어기 노드에서 계산한 모터 신호 수신)
        motor_sub_ = this->create_subscription<std_msgs::msg::UInt16MultiArray>(
            "/motor/output", 10, std::bind(&UartBridgeNode::motor_callback, this, std::placeholders::_1));

        // 수신 스레드 가동 — 퍼블리셔를 다 만든 **뒤에** 띄운다 (스레드가 곧바로 발행한다).
        running_ = true;
        rx_thread_ = std::thread(&UartBridgeNode::rx_worker, this);

        RCLCPP_INFO(this->get_logger(), "[UART Bridge] 수신 스레드 가동 (도착 구동 — 타이머 폴링 아님).");
    }

    ~UartBridgeNode() {
        // 수신 스레드를 먼저 세운다. poll 타임아웃이 POLL_TIMEOUT_MS 라 그 안에 빠져나온다.
        // fd 를 닫는 것은 그 다음이다 — 순서가 바뀌면 스레드가 닫힌 fd 를 읽는다.
        running_ = false;
        if (rx_thread_.joinable()) rx_thread_.join();
        // 노드 소멸 시 파일 디스크립터 누수 방지
        if (uart_fd_ >= 0) {
            close(uart_fd_);
            RCLCPP_INFO(this->get_logger(), "[UART Bridge] 하드웨어 자원이 안전하게 해제되었습니다.");
        }
    }

private:
    // UART 포트를 열고 raw / 논블로킹 모드로 설정한다.
    // 반환값: 성공 시 fd(>=0), 실패 시 -1
    int init_uart() {
        // O_NOCTTY : 이 포트를 프로세스의 제어 터미널로 삼지 않음
        // O_NDELAY : 논블로킹 개방 -> read()가 데이터 없을 때 -1로 즉시 반환 (타이머가 멈추지 않음)
        uart_fd_ = open(UART_PORT, O_RDWR | O_NOCTTY | O_NDELAY);
        if (uart_fd_ == -1) return -1;

        struct termios options;
        // 현재 설정을 읽어와서 일부만 덮어쓴다. 실패하면 options 가 쓰레기라 그대로 진행하면
        // 엉뚱한 설정이 조용히 들어간다 — 포트를 닫고 실패로 돌려보낸다.
        if (tcgetattr(uart_fd_, &options) != 0) {
            RCLCPP_ERROR(this->get_logger(), "[UART Bridge] tcgetattr 실패: %s", strerror(errno));
            close(uart_fd_); uart_fd_ = -1;
            return -1;
        }

        cfsetispeed(&options, BAUDRATE); // 입력 보드레이트 115200
        cfsetospeed(&options, BAUDRATE); // 출력 보드레이트 115200

        // raw 모드: 캐노니컬 입력/에코/신호문자/개행 변환 등을 모두 끈다.
        // 바이너리 패킷을 다루므로 커널이 바이트를 가공하면 안 된다.
        cfmakeraw(&options);
        options.c_cflag &= ~CRTSCTS; // 라즈베리파이 5 전용 RTS/CTS 하드웨어 흐름제어 차단
        // CS8    : 데이터 8비트
        // CREAD  : 수신 활성화
        // CLOCAL : 모뎀 제어선(DCD) 무시 -> 3선(TX/RX/GND) 연결에서 필수
        options.c_cflag |= (CS8 | CREAD | CLOCAL);

        tcflush(uart_fd_, TCIOFLUSH);            // 부팅 중 쌓인 쓰레기 바이트 폐기
        // 설정 즉시 적용. 실패하면 raw 모드가 아닐 수 있어(커널이 바이트를 가공) 패킷이
        // 영영 안 맞는다 — "수신 0" 으로 조용히 도는 대신 여기서 실패시킨다.
        if (tcsetattr(uart_fd_, TCSANOW, &options) != 0) {
            RCLCPP_ERROR(this->get_logger(), "[UART Bridge] tcsetattr 실패: %s", strerror(errno));
            close(uart_fd_); uart_fd_ = -1;
            return -1;
        }
        return uart_fd_;
    }

    // 제어 노드단에서 모터 토픽 요청이 들어오면 패킷 조립 후 nRF52840으로 송신
    void motor_callback(const std_msgs::msg::UInt16MultiArray::SharedPtr msg) {
        // 4채널 미만이거나 포트가 안 열렸으면 무시 (배열 범위 초과 방지)
        if (msg->data.size() < 4 || uart_fd_ < 0) return;

        MotorPacket pkt;
        pkt.header = 0xAA;
        pkt.motor1 = msg->data[0];
        pkt.motor2 = msg->data[1];
        pkt.motor3 = msg->data[2];
        pkt.motor4 = msg->data[3];

        // 체크섬 계산: 구조체를 바이트 배열로 보고 [1 .. size-2] 구간, 즉
        // 헤더(index 0)와 체크섬 필드(마지막) 자신을 뺀 본문 8바이트를 단순 덧셈.
        // uint8_t 오버플로는 자연스러운 mod-256 누산으로 의도된 동작.
        uint8_t txSum = 0;
        uint8_t* txPtr = (uint8_t*)&pkt;
        for (size_t i = 1; i < sizeof(MotorPacket) - 1; i++) {
            txSum += txPtr[i];
        }
        pkt.checksum = txSum;

        // 10바이트를 한 번에 write. 논블로킹이라 커널 TX 버퍼가 가득 차면 실패하거나
        // 일부만 나갈 수 있다 — 둘 다 nRF 쪽에서는 깨진 패킷이므로 같이 실패로 센다.
        // 이 콜백은 100Hz 라 경고는 1초에 한 줄로 솎는다(예전엔 실패가 이어지면 초당 100줄).
        const ssize_t w = write(uart_fd_, &pkt, sizeof(MotorPacket));
        if (w != static_cast<ssize_t>(sizeof(MotorPacket))) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                "nRF52840 측으로 모터 데이터 전송 실패 (write=%zd/%zu, %s).",
                w, sizeof(MotorPacket), w < 0 ? strerror(errno) : "일부만 나감");
        }
    }

    // =========================================================================
    //  수신 스레드 — 바이트가 도착하면 깨어나 패킷을 조립하고, 완성되는 즉시 발행한다
    // =========================================================================
    void rx_worker() {
        using clock = std::chrono::steady_clock;
        const auto t_start = clock::now();
        auto t_last_pkt = t_start;     // 마지막 유효 패킷 시각 (무수신 감시용)
        int  silent_stage = 0;         // 무수신 경고 단계: 0 정상 / 1 = 1초 / 2 = 10초 / 3+ = 60초마다

        struct pollfd pfd;
        pfd.fd = uart_fd_;
        pfd.events = POLLIN;
        uint8_t chunk[256];

        while (running_.load(std::memory_order_relaxed) && rclcpp::ok()) {
            pfd.revents = 0;
            // 바이트가 올 때까지 잔다. 타임아웃은 종료 플래그와 무수신 감시를 위해서만 있다.
            const int pr = poll(&pfd, 1, POLL_TIMEOUT_MS);
            if (pr < 0) {
                if (errno == EINTR) continue;
                RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                    "[UART Bridge] poll 실패: %s", strerror(errno));
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
                continue;
            }

            int n_pkt = 0;   // 이번에 깨어나 완성·발행한 유효 패킷 수
            if (pr > 0) {
                if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
                    // 포트 자체의 오류. poll 이 즉시 되돌아오므로 쉬지 않으면 CPU 를 태운다.
                    RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                        "[UART Bridge] UART 포트 오류 (revents=0x%x)", static_cast<unsigned>(pfd.revents));
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                }
                // 커널 버퍼에 쌓인 만큼 한 번에 끌어온다 (2026-10-31: 바이트 단위 read -> 덩어리 read).
                // 덩어리가 꽉 차서 돌아왔을 때만 더 읽는다 — 덜 찼으면 버퍼가 빈 것이라,
                // EAGAIN 을 확인하러 read 를 한 번 더 부르는 것은 낭비다(더 왔으면 poll 이 바로 깨운다).
                ssize_t n;
                do {
                    n = read(uart_fd_, chunk, sizeof(chunk));
                    for (ssize_t ci = 0; ci < n; ci++)
                        if (feed_byte(chunk[ci])) n_pkt++;
                } while (n == static_cast<ssize_t>(sizeof(chunk)));
            }

            const auto t_now = clock::now();
            if (n_pkt > 0) {
                if (silent_stage > 0)
                    RCLCPP_WARN(this->get_logger(), "[UART Bridge] nRF 수신 재개 (%.1f초 공백).",
                        std::chrono::duration<double>(t_now - t_last_pkt).count());
                silent_stage = 0;
                t_last_pkt = t_now;

                // 한 번 깨어나 패킷이 2개 이상 = 이 스레드가 10ms 넘게 늦게 깨어났다 (Pi 쪽 지연).
                // 패킷은 전부 발행했다. 기동 직후 1초는 포트를 열기 전부터 쌓인 백로그라 세지 않는다.
                if (n_pkt >= 2 && t_now - t_start > std::chrono::seconds(1)) {
                    const uint32_t c = ++burst_count_;
                    if (c == 1 || c == 10 || c == 100 || c % 1000 == 0)
                        RCLCPP_WARN(this->get_logger(),
                            "[UART Bridge] 패킷 %d개가 한꺼번에 읽힘 (누적 %u회) — 수신 스레드가 약 %d ms "
                            "늦게 깨어났다(Pi 쪽 지연). 버리지 않고 전부 발행함.", n_pkt, c, (n_pkt - 1) * 10);
                }
            } else {
                // 무수신 감시. 2026-11-25 에 nRF 가 두 기동 내내 0바이트였는데 이 노드는 아무 말도
                // 하지 않았다 — 저널에 흔적이 없어 CSV 를 열어 보고서야 알았다. 1초, 10초, 그 뒤
                // 60초마다 한 줄 찍는다.
                const double gap = std::chrono::duration<double>(t_now - t_last_pkt).count();
                const double thr = (silent_stage == 0) ? 1.0 : (silent_stage == 1) ? 10.0
                                                             : 60.0 * (silent_stage - 1);
                if (gap >= thr) {
                    RCLCPP_ERROR(this->get_logger(),
                        "[UART Bridge] nRF 로부터 %.0f초째 유효 패킷 없음 — nRF 전원·배선(TX/RX/GND) 확인. "
                        "IMU·조종기 토픽이 멈춰 있다.", gap);
                    silent_stage++;
                }
            }
        }
    }

    // 바이트 하나를 상태기계에 넣는다. 유효 패킷이 완성돼 발행했으면 true.
    // (수신 스레드 전용 — 파서 상태는 다른 스레드가 건드리지 않는다)
    bool feed_byte(const uint8_t byte) {
        switch (state_) {
            case 0:  // 첫 동기화 바이트 0xBB 탐색
                if (byte == 0xBB) { state_ = 1; recv_buf_[0] = byte; buf_idx_ = 1; }
                break;
            case 1:  // 두 번째 동기화 바이트 0xCC 확인
                if (byte == 0xCC) { state_ = 2; recv_buf_[1] = byte; buf_idx_ = 2; }
                // 0xBB가 연속으로 오면 그것을 새 시작점으로 간주 (0xBB 0xBB 0xCC 대응)
                else if (byte == 0xBB) { state_ = 1; recv_buf_[0] = byte; buf_idx_ = 1; }
                else { state_ = 0; buf_idx_ = 0; }  // 동기 실패 -> 처음부터 다시 탐색
                break;
            case 2:  // 남은 44바이트 페이로드 수집
                recv_buf_[buf_idx_++] = byte;
                if (buf_idx_ == static_cast<int>(sizeof(SensorPacket))) {  // 46바이트 다 모임
                    SensorPacket pkt;
                    memcpy(&pkt, recv_buf_, sizeof(SensorPacket));  // packed 구조체로 캐스팅

                    // 무결성 검사: 헤더 2바이트와 체크섬 자신을 제외한
                    // [2 .. size-2] 구간(43바이트)의 XOR 누산.
                    uint8_t rxXor = 0;
                    const uint8_t *rxPtr = reinterpret_cast<const uint8_t *>(&pkt);
                    for (size_t k = 2; k < sizeof(SensorPacket) - 1; k++) rxXor ^= rxPtr[k];

                    // 검증 성패와 무관하게 상태 머신은 초기화하고 다음 패킷을 찾는다
                    state_ = 0;
                    buf_idx_ = 0;

                    if (rxXor == pkt.checksum) {
                        publish_packet(pkt);
                        return true;
                    }
                    // 체크섬 불일치 — 폐기하고 다음 헤더부터 재동기. 예전에는 흔적이 없었다.
                    // 기동 직후 반쪽 패킷에서 한두 번 나는 것은 정상이고, 계속 늘면 배선·잡음이다.
                    const uint32_t c = ++checksum_fail_count_;
                    if (c == 10 || c == 100 || c % 1000 == 0)
                        RCLCPP_WARN(this->get_logger(),
                            "[UART Bridge] 체크섬 불일치 패킷 폐기 (누적 %u회) — 계속 늘면 UART 배선·잡음 확인.", c);
                }
                break;
        }
        return false;
    }

    // 전압[V] -> 센티볼트 정수. 예전의 static_cast 는 버림이라 22.67 V 가 2266 으로 나갔고
    // (float 22.67 = 22.6699997…), NaN/Inf 의 정수 변환은 정의되지 않은 동작이다.
    static int32_t centivolt(const float v) {
        if (!std::isfinite(v)) return 0;
        return static_cast<int32_t>(std::lround(std::clamp(v, -1000.0f, 1000.0f) * 100.0f));
    }

    // 유효 패킷 하나를 세 토픽으로 발행한다 (수신 스레드에서 호출).
    void publish_packet(const SensorPacket &rxPkt) {
        const auto current_time = this->now();  // 세 토픽이 같은 타임스탬프를 공유 (= Pi 도착 시각)

        // 1. nRF발 가속도/각속도 6축 Raw 토픽 브로드캐스트
        //    (orientation / covariance는 채우지 않음 -> 필터 노드가 후처리한다는 전제)
        auto imu_msg = sensor_msgs::msg::Imu();
        imu_msg.header.stamp = current_time;
        imu_msg.header.frame_id = "imu_link";  // TF 트리상의 IMU 좌표계 이름
        imu_msg.linear_acceleration.x = rxPkt.ax;
        imu_msg.linear_acceleration.y = rxPkt.ay;
        imu_msg.linear_acceleration.z = rxPkt.az;
        imu_msg.angular_velocity.x = rxPkt.gx;
        imu_msg.angular_velocity.y = rxPkt.gy;
        imu_msg.angular_velocity.z = rxPkt.gz;
        imu_pub_->publish(imu_msg);

        // 2. 조종기 스틱 값 마샬링 (Roll, Pitch, Yaw, Throttle)
        //    쿼터니언 타입을 실제 회전이 아닌 float 4개 컨테이너로 전용(轉用)한 형태.
        auto rc_cmd_msg = geometry_msgs::msg::Quaternion();
        rc_cmd_msg.x = rxPkt.roll;
        rc_cmd_msg.y = rxPkt.pitch;
        rc_cmd_msg.z = rxPkt.yaw;
        rc_cmd_msg.w = rxPkt.throttle;
        rc_cmd_pub_->publish(rc_cmd_msg);

        // 3. 로봇 배터리 및 부가 정보 데이터 정수 변환 스케일 전송
        //    Int32MultiArray라 실수를 못 담으므로 전압은 x100 (센티볼트) 정수로 인코딩.
        //    소비 측에서 반드시 /100.0 으로 되돌려야 함.
        //    [0]=btn1, [1]=btn2, [2]=vbat1*100, [3]=vbat2*100, [4]=rssi
        auto rc_status_msg = std_msgs::msg::Int32MultiArray();
        rc_status_msg.data = {
            rxPkt.btn1,
            rxPkt.btn2,
            centivolt(rxPkt.vbat1),
            centivolt(rxPkt.vbat2),
            rxPkt.rssi
        };
        rc_status_pub->publish(rc_status_msg);
    }

    int uart_fd_;                                   // UART 파일 디스크립터 (-1 = 미개방)
    static constexpr int POLL_TIMEOUT_MS = 100;     // poll 타임아웃 — 종료 플래그·무수신 감시 주기 (수신 지연과 무관)
    std::thread rx_thread_;                         // 수신 스레드 (2026-12-04)
    std::atomic<bool> running_{false};              // 수신 스레드 종료 신호
    // 패킷 조립 상태 — **수신 스레드 전용** (예전엔 uart_rx_loop 의 static 지역변수였다)
    uint8_t recv_buf_[64] = {0};                    // 46바이트 패킷보다 넉넉한 조립용 버퍼
    int buf_idx_ = 0;                               // 현재까지 쌓인 바이트 수
    int state_ = 0;                                 // 0=헤더1 대기, 1=헤더2 대기, 2=페이로드 수집
    uint32_t burst_count_ = 0;                      // 한 번 깨어나 패킷 2개 이상을 읽은 횟수 = 수신 스레드 지연 (기동 1초 제외)
    uint32_t checksum_fail_count_ = 0;              // 체크섬 불일치로 버린 패킷 수
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Quaternion>::SharedPtr rc_cmd_pub_;
    rclcpp::Publisher<std_msgs::msg::Int32MultiArray>::SharedPtr rc_status_pub;
    rclcpp::Subscription<std_msgs::msg::UInt16MultiArray>::SharedPtr motor_sub_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<UartBridgeNode>());  // executor 는 송신 콜백만 돈다 — 수신은 노드의 전용 스레드
    rclcpp::shutdown();
    return 0;
}
