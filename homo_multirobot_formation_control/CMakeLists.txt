cmake_minimum_required(VERSION 3.8)
project(homo_multirobot_formation_control)

# Default to C++17 (std::clamp, etc.)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
find_package(osqp_vendor REQUIRED)
find_package(osqp REQUIRED)
get_filename_component(OSQP_PREFIX "${osqp_DIR}/../../.." ABSOLUTE)

option(BUILD_LEGACY_CONTROLLERS
  "Build controllers other than formation_control_node_6d_map_hpc_artstein and formation_control_node_6d_ltv_mpc"
  OFF)

if(BUILD_LEGACY_CONTROLLERS)
add_executable(formation_control_node
  src/main.cpp
  src/formation_control_node.cpp
)

target_include_directories(formation_control_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)

ament_target_dependencies(formation_control_node
  rclcpp
  geometry_msgs
  nav_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

target_link_libraries(formation_control_node
  Eigen3::Eigen
)

install(TARGETS formation_control_node
  DESTINATION lib/${PROJECT_NAME}
)

# ---- 4D Artstein-HPC 鎺у埗鍣紙杈撳叆鏃跺欢绛変环鍙樻崲锛宒oc/artstein_reduction.md锛?---
add_executable(formation_control_node_4d_artstein
  src/main_4d_artstein.cpp
  src/formation_control_node_4d_artstein.cpp
)

target_include_directories(formation_control_node_4d_artstein PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)

ament_target_dependencies(formation_control_node_4d_artstein
  rclcpp
  geometry_msgs
  nav_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

target_link_libraries(formation_control_node_4d_artstein
  Eigen3::Eigen
)

install(TARGETS formation_control_node_4d_artstein
  DESTINATION lib/${PROJECT_NAME}
)

endif()

add_executable(formation_control_node_6d_map_hpc_artstein
  src/main_6d_map_hpc_artstein.cpp
  src/formation_control_node_6d_map_hpc_artstein.cpp
)
target_include_directories(formation_control_node_6d_map_hpc_artstein PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
ament_target_dependencies(formation_control_node_6d_map_hpc_artstein
  rclcpp geometry_msgs std_msgs nav_msgs tf2 tf2_ros tf2_geometry_msgs)
target_link_libraries(formation_control_node_6d_map_hpc_artstein Eigen3::Eigen)
install(TARGETS formation_control_node_6d_map_hpc_artstein DESTINATION lib/${PROJECT_NAME})

# body 系航向耦合 LTV-MPC（对应 ltv_mpc_sim 的 BodyLtvMpc）。
add_executable(formation_control_node_6d_ltv_mpc src/main_6d_ltv_mpc.cpp src/formation_control_node_6d_ltv_mpc.cpp src/body_ltv_mpc_6d.cpp src/delay_aware_mpc_6d.cpp)
target_include_directories(formation_control_node_6d_ltv_mpc PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include/${PROJECT_NAME}> "${OSQP_PREFIX}/include")
ament_target_dependencies(formation_control_node_6d_ltv_mpc rclcpp geometry_msgs std_msgs nav_msgs tf2 tf2_ros)
target_link_libraries(formation_control_node_6d_ltv_mpc Eigen3::Eigen ${osqp_vendor_LIBRARIES})
install(TARGETS formation_control_node_6d_ltv_mpc DESTINATION lib/${PROJECT_NAME})

if(BUILD_LEGACY_CONTROLLERS)

add_executable(formation_control_node_6d_map_hpc
  src/main_6d_map_hpc.cpp
  src/formation_control_node_6d_map_hpc.cpp
)
target_include_directories(formation_control_node_6d_map_hpc PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
ament_target_dependencies(formation_control_node_6d_map_hpc
  rclcpp geometry_msgs nav_msgs tf2 tf2_ros tf2_geometry_msgs)
target_link_libraries(formation_control_node_6d_map_hpc Eigen3::Eigen)
install(TARGETS formation_control_node_6d_map_hpc DESTINATION lib/${PROJECT_NAME})

add_executable(formation_control_node_6d_delay_mpc src/main_6d_delay_mpc.cpp src/formation_control_node_6d_delay_mpc.cpp src/delay_aware_mpc_6d.cpp)
target_include_directories(formation_control_node_6d_delay_mpc PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include/${PROJECT_NAME}> "${OSQP_PREFIX}/include")
ament_target_dependencies(formation_control_node_6d_delay_mpc rclcpp geometry_msgs nav_msgs tf2 tf2_ros tf2_geometry_msgs)
target_link_libraries(formation_control_node_6d_delay_mpc Eigen3::Eigen ${osqp_vendor_LIBRARIES})
install(TARGETS formation_control_node_6d_delay_mpc DESTINATION lib/${PROJECT_NAME})

# ---- 以下目标暂不编译，降低实物 ARM 的内存占用；需要时改为 if(TRUE)。--------
if(FALSE)

# ---- 4D Artstein-LQR 对照控制器（同一预测层 + DARE-LQR）------------------
add_executable(formation_control_node_4d_artstein_lqr
  src/main_4d_artstein_lqr.cpp
  src/formation_control_node_4d_artstein_lqr.cpp
)

target_include_directories(formation_control_node_4d_artstein_lqr PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)

ament_target_dependencies(formation_control_node_4d_artstein_lqr
  rclcpp
  geometry_msgs
  nav_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

target_link_libraries(formation_control_node_4d_artstein_lqr
  Eigen3::Eigen
)

install(TARGETS formation_control_node_4d_artstein_lqr
  DESTINATION lib/${PROJECT_NAME}
)

endif()

# ---- 6D Artstein Disc 控制器（方向 A: 平移/偏航预测 + 6D Disc HPC）--------
add_executable(formation_control_node_6d_artstein_disc
  src/main_6d_artstein_disc.cpp
  src/formation_control_node_6d_artstein_disc.cpp
)

target_include_directories(formation_control_node_6d_artstein_disc PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)

ament_target_dependencies(formation_control_node_6d_artstein_disc
  rclcpp
  geometry_msgs
  nav_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

target_link_libraries(formation_control_node_6d_artstein_disc
  Eigen3::Eigen
)

install(TARGETS formation_control_node_6d_artstein_disc
  DESTINATION lib/${PROJECT_NAME}
)

if(FALSE)

add_executable(formation_control_node_6d_artstein_disc_hocbf
  src/main_6d_artstein_disc_hocbf.cpp
  src/formation_control_node_6d_artstein_disc_hocbf.cpp
  src/hocbf_safety_filter.cpp
)
target_include_directories(formation_control_node_6d_artstein_disc_hocbf PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
ament_target_dependencies(formation_control_node_6d_artstein_disc_hocbf rclcpp geometry_msgs nav_msgs sensor_msgs tf2 tf2_ros tf2_geometry_msgs)
target_link_libraries(formation_control_node_6d_artstein_disc_hocbf Eigen3::Eigen)
install(TARGETS formation_control_node_6d_artstein_disc_hocbf DESTINATION lib/${PROJECT_NAME})

endif()

endif()

# ---- 浠ヤ笅鐩爣鍦ㄥ皬杞︿笂鍐呭瓨涓嶅缂栬瘧锛屾殏鏃惰烦杩?---- 鍙湪 WSL/寮烘満鍣ㄤ笂鍙栨秷娉ㄩ噴
# ---- 6D 绂绘暎澶氳竟褰㈢紪闃熸帶鍒跺櫒 ---------------------------------------------------
# add_executable(formation_control_node_6d_disc
#   src/main_6d_disc.cpp
#   src/formation_control_node_6d_disc.cpp
# )

# target_include_directories(formation_control_node_6d_disc PUBLIC
#   $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
#   $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
# )

# ament_target_dependencies(formation_control_node_6d_disc
#   rclcpp
#   geometry_msgs
#   nav_msgs
#   tf2
#   tf2_ros
#   tf2_geometry_msgs
# )

# target_link_libraries(formation_control_node_6d_disc
#   Eigen3::Eigen
# )

# install(TARGETS formation_control_node_6d_disc
#   DESTINATION lib/${PROJECT_NAME}
# )

## ---- 6D+OA 杩愬姩瀛︽ā鍨嬫帶鍒跺櫒 (甯﹂伩闅? -----------------------------------------
# add_executable(formation_control_node_6d_oa
#   src/main_6d_oa.cpp
#   src/formation_control_node_6d_oa.cpp
#   src/obstacle_avoider.cpp
# )

# target_include_directories(formation_control_node_6d_oa PUBLIC
#   $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
#   $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
# )

# ament_target_dependencies(formation_control_node_6d_oa
#   rclcpp
#   geometry_msgs
#   nav_msgs
#   sensor_msgs
#   tf2
#   tf2_ros
#   tf2_geometry_msgs
# )

# target_link_libraries(formation_control_node_6d_oa
#   Eigen3::Eigen
# )

# install(TARGETS formation_control_node_6d_oa
#   DESTINATION lib/${PROJECT_NAME}
# )

install(DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/leader_circle.py
  scripts/leader_circle_closed_loop.py
  scripts/leader_circle_closed_loop_map.py
  scripts/leader_eight.py
  scripts/leader_eight_closed_loop_map.py
  scripts/record_trajectory.py
  scripts/virtual_leader_circle.py
  scripts/measure_motor_latency.py
  scripts/measure_mocap_velocity_model.py
  scripts/measure_mocap_step_latency.py
  scripts/experiment_trial_coordinator.py
  scripts/measure_cross_machine_delay.py
  scripts/sim_motor_delay.py
  scripts/sim_4d_hpc_artstein_compare.py
  scripts/sim_6d_disc_artstein_compare.py
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES
  scripts/experiment_sync.py
  scripts/experiment_trial_core.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  add_executable(test_delay_aware_mpc_6d test/test_delay_aware_mpc_6d.cpp src/delay_aware_mpc_6d.cpp)
  target_include_directories(test_delay_aware_mpc_6d PRIVATE include "${OSQP_PREFIX}/include")
  target_link_libraries(test_delay_aware_mpc_6d Eigen3::Eigen ${osqp_vendor_LIBRARIES})
  add_test(NAME test_delay_aware_mpc_6d COMMAND test_delay_aware_mpc_6d)
  add_test(NAME test_6d_delay_mpc_interface COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_6d_delay_mpc_interface.py)

  add_executable(test_body_ltv_mpc_6d test/test_body_ltv_mpc_6d.cpp src/body_ltv_mpc_6d.cpp)
  target_include_directories(test_body_ltv_mpc_6d PRIVATE include "${OSQP_PREFIX}/include")
  target_link_libraries(test_body_ltv_mpc_6d Eigen3::Eigen ${osqp_vendor_LIBRARIES})
  add_test(NAME test_body_ltv_mpc_6d COMMAND test_body_ltv_mpc_6d)

  add_test(NAME test_6d_map_hpc_baseline
    COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_6d_map_hpc_baseline.py)

  add_test(NAME test_record_trajectory_yaml
    COMMAND ${Python3_EXECUTABLE} -m pytest -q
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_record_trajectory_yaml.py)

  add_test(NAME test_measure_mocap_step_latency
    COMMAND ${Python3_EXECUTABLE} -m pytest -q
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_measure_mocap_step_latency.py)

  add_test(NAME test_experiment_trial_core
    COMMAND ${Python3_EXECUTABLE} -m pytest -q
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_experiment_trial_core.py)

  add_test(NAME test_experiment_sync
    COMMAND ${Python3_EXECUTABLE} -m pytest -q
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_experiment_sync.py)

  add_test(NAME test_experiment_trial_coordinator
    COMMAND ${Python3_EXECUTABLE} -m pytest -q
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_experiment_trial_coordinator.py)

  add_test(NAME test_launch_yaml_defaults
    COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_launch_yaml_defaults.py)

  add_test(NAME test_6d_map_hpc_artstein_forward_prediction
    COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_6d_map_hpc_artstein_forward_prediction.py)

  add_test(NAME test_two_robot_launch_config_defaults
    COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_two_robot_launch_config_defaults.py)

  add_test(NAME test_sim_4d_hpc_artstein_compare
    COMMAND ${Python3_EXECUTABLE}
    -m pytest -q
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_sim_4d_hpc_artstein_compare.py)

  add_test(NAME test_leader_circle_closed_loop
    COMMAND ${Python3_EXECUTABLE}
    -m pytest -q
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_leader_circle_closed_loop.py)

  add_test(NAME test_leader_circle_closed_loop_map
    COMMAND ${Python3_EXECUTABLE}
    -m pytest -q
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_leader_circle_closed_loop_map.py)

  add_test(NAME test_leader_circle_launch_defaults
    COMMAND ${Python3_EXECUTABLE}
    -m pytest -q
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_leader_circle_launch_defaults.py)

  add_executable(test_6d_map_hpc_artstein_controller
    test/test_6d_map_hpc_artstein_controller.cpp
  )
  target_include_directories(test_6d_map_hpc_artstein_controller PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
  )
  target_link_libraries(test_6d_map_hpc_artstein_controller Eigen3::Eigen)
  add_test(NAME test_6d_map_hpc_artstein_controller
    COMMAND test_6d_map_hpc_artstein_controller)

  add_executable(test_artstein_predictor_nd
    test/test_artstein_predictor_nd.cpp
  )
  target_include_directories(test_artstein_predictor_nd PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
  )
  target_link_libraries(test_artstein_predictor_nd Eigen3::Eigen)
  add_test(NAME test_artstein_predictor_nd
    COMMAND test_artstein_predictor_nd)

  add_executable(test_lqr_controller_4d_artstein
    test/test_lqr_controller_4d_artstein.cpp
  )
  target_include_directories(test_lqr_controller_4d_artstein PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
  )
  target_link_libraries(test_lqr_controller_4d_artstein
    Eigen3::Eigen
  )
  add_test(NAME test_lqr_controller_4d_artstein
    COMMAND test_lqr_controller_4d_artstein)

  add_executable(test_formation_radial_safety
    test/test_formation_radial_safety.cpp
  )
  target_include_directories(test_formation_radial_safety PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
  )
  target_link_libraries(test_formation_radial_safety
    Eigen3::Eigen
  )
  add_test(NAME test_formation_radial_safety
    COMMAND test_formation_radial_safety)

  add_executable(test_lpc_controller_params
    test/test_lpc_controller_params.cpp
  )
  target_include_directories(test_lpc_controller_params PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
  )
  target_link_libraries(test_lpc_controller_params
    Eigen3::Eigen
  )
  add_test(NAME test_lpc_controller_params
    COMMAND test_lpc_controller_params)

  add_executable(test_homo_controller_4d_artstein
    test/test_homo_controller_4d_artstein.cpp
  )
  target_include_directories(test_homo_controller_4d_artstein PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
  )
  target_link_libraries(test_homo_controller_4d_artstein
    Eigen3::Eigen
  )
  add_test(NAME test_homo_controller_4d_artstein
    COMMAND test_homo_controller_4d_artstein)

  add_executable(test_leader_command_delta_feedforward
    test/test_leader_command_delta_feedforward.cpp
  )
  target_include_directories(test_leader_command_delta_feedforward PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
  )
  target_link_libraries(test_leader_command_delta_feedforward
    Eigen3::Eigen
  )
  add_test(NAME test_leader_command_delta_feedforward
    COMMAND test_leader_command_delta_feedforward)

  add_executable(test_experiment_sync_gate
    test/test_experiment_sync_gate.cpp
  )
  target_include_directories(test_experiment_sync_gate PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
  )
  add_test(NAME test_experiment_sync_gate COMMAND test_experiment_sync_gate)

  add_executable(test_yaw_pd_controller test/test_yaw_pd_controller.cpp)
  target_include_directories(test_yaw_pd_controller PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
  )
  target_link_libraries(test_yaw_pd_controller Eigen3::Eigen)
  add_test(NAME test_yaw_pd_controller COMMAND test_yaw_pd_controller)

  add_executable(test_hocbf_safety_filter
    test/test_hocbf_safety_filter.cpp
    src/hocbf_safety_filter.cpp
  )
  target_include_directories(test_hocbf_safety_filter PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
  )
  target_link_libraries(test_hocbf_safety_filter Eigen3::Eigen)
  add_test(NAME test_hocbf_safety_filter COMMAND test_hocbf_safety_filter)

  add_executable(test_6d_map_hpc_polygon
    test/test_6d_map_hpc_polygon.cpp
  )
  target_include_directories(test_6d_map_hpc_polygon PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
  )
  target_link_libraries(test_6d_map_hpc_polygon Eigen3::Eigen)
  add_test(NAME test_6d_map_hpc_polygon COMMAND test_6d_map_hpc_polygon)
endif()

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

