cmake_minimum_required(VERSION 3.8)
project(fish_robot_pkg)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O2)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(Eigen3 3.4 REQUIRED)

find_library(M_LIB m REQUIRED)

# =================================================================
# 1. UART Bridge Node
# =================================================================
add_executable(uart_bridge_node src/uart_bridge_node.cpp)
ament_target_dependencies(uart_bridge_node rclcpp std_msgs geometry_msgs sensor_msgs)
target_link_libraries(uart_bridge_node ${M_LIB})

# =================================================================
# 2. I2C Driver Node
# =================================================================
add_executable(i2c_driver_node src/i2c_driver_node.cpp)
ament_target_dependencies(i2c_driver_node rclcpp std_msgs geometry_msgs sensor_msgs)
target_link_libraries(i2c_driver_node ${M_LIB})

# =================================================================
# 4. PID Control Node
# =================================================================
add_executable(pid_control_node src/pid_control_node.cpp)
ament_target_dependencies(pid_control_node rclcpp std_msgs geometry_msgs sensor_msgs)
target_link_libraries(pid_control_node ${M_LIB})

# =================================================================
# 5. RPM Driver Node
# =================================================================
add_executable(rpm_driver_node src/rpm_driver_node.cpp)
ament_target_dependencies(rpm_driver_node rclcpp std_msgs geometry_msgs sensor_msgs)
target_link_libraries(rpm_driver_node gpiodcxx) # [수정] 다시 gpiodcxx로 복구 완료!

# =================================================================
# 6. Data Logger Node
# =================================================================
add_executable(data_logger_node src/data_logger_node.cpp)
ament_target_dependencies(data_logger_node rclcpp std_msgs geometry_msgs sensor_msgs)
target_link_libraries(data_logger_node ${M_LIB})

# =================================================================
# 7. Auto Scenario Node 
# =================================================================
add_executable(auto_scenario_node src/auto_scenario_node.cpp)
ament_target_dependencies(auto_scenario_node rclcpp std_msgs geometry_msgs sensor_msgs)
target_link_libraries(auto_scenario_node ${M_LIB})

# =================================================================
# 8. State Estimation EKF Node (제어 경로 자세 추정 — 구 state_estimation_node 대체)
# =================================================================
# std_srvs: /calibrate_mag 서비스 소유권이 구 state_estimation_node 에서 이 노드로
# 이관됐다 (btn2 길게 / 서비스 -> magneto_cal.py 실행). 같은 서비스를 두 노드가
# 광고하면 어느 서버가 응답할지 정의되지 않으므로 **구 노드와 동시 실행 금지** —
# launch 에서 구 노드를 뺀 이유이기도 하다 (/filtered/attitude 발행자 중복도 같은 문제).
add_executable(state_estimation_ekf_node src/state_estimation_ekf_node.cpp)
ament_target_dependencies(state_estimation_ekf_node rclcpp std_msgs geometry_msgs sensor_msgs std_srvs)
# ament_target_dependencies 가 plain 시그니처를 쓰므로 여기도 plain 이어야 한다
# (혼용하면 "The plain signature ... has already been used" 하드 에러).
target_link_libraries(state_estimation_ekf_node ${M_LIB} Eigen3::Eigen)

# === 9. 수심/속도 추정 노드 ===
# 압력 3채널 -> 수심(현재) + 전진 속도(다음 단계). 관측 전용이며 어떤 제어
# 루프도 아직 구독하지 않는다. Eigen 불필요 — 기하가 닫힌 형태 세 줄로 끝난다.
add_executable(hydro_estimator_node src/hydro_estimator_node.cpp)
ament_target_dependencies(hydro_estimator_node rclcpp std_msgs geometry_msgs sensor_msgs std_srvs)   # sensor_msgs: /raw/imu_6dof (대기창 정지 판정, 2026-09-16)
target_link_libraries(hydro_estimator_node ${M_LIB})

# 전진 속도 융합 (2026-11-04): MPU9250 적분 + 요 보정 차압 → 상보 융합. 관측 전용.
# 파이썬 거울 scripts/fusion/speed_fusion_rt.py 와 1:1 — 수식은 그쪽을 먼저 고친다.
add_executable(speed_fusion_node src/speed_fusion_node.cpp)
ament_target_dependencies(speed_fusion_node rclcpp std_msgs geometry_msgs sensor_msgs)
target_link_libraries(speed_fusion_node ${M_LIB})

install(TARGETS
  uart_bridge_node
  i2c_driver_node
  pid_control_node
  rpm_driver_node
  data_logger_node
  auto_scenario_node
  state_estimation_ekf_node
  hydro_estimator_node
  speed_fusion_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

# 개발 도구 (로봇에 상주하지 않는다. 지자기 보정과 그 검증용)
#   ros2 run fish_robot_pkg magneto_cal.py
#   ros2 run fish_robot_pkg verify_spin.py
#   ros2 run fish_robot_pkg dip_check.py     # 실험 전 복각 점검 (magneto_cal.py 를 import 한다 — 같이 설치)
install(PROGRAMS
  scripts/magneto_cal.py
  scripts/verify_spin.py
  scripts/dip_check.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()