# sim/robot-gz-sim/adapters/agent_drive unit tests (no GPU, no Gazebo container, no ROS).
# Loopback fakes bind kernel-assigned ephemeral ports (tcp://127.0.0.1:*).

include(FetchContent)
FetchContent_Declare(
    googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG        v1.14.0
    GIT_SHALLOW    TRUE
)
set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
set(BUILD_GMOCK   OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)
include(GoogleTest)
find_package(Threads REQUIRED)
find_package(nlohmann_json REQUIRED)

# 1. Standalone ROS-free GZS1 codec and loopback socket tests.
add_executable(test_gazebo_sim_link
    ${CMAKE_SOURCE_DIR}/sim/robot-gz-sim/cpp/tests/gazebo_sim_link_messages_tests.cpp
    ${CMAKE_SOURCE_DIR}/sim/robot-gz-sim/cpp/tests/gazebo_sim_link_sockets_tests.cpp
)
target_link_libraries(test_gazebo_sim_link PRIVATE gazebo_sim_link_client PkgConfig::LIBZMQ GTest::gtest_main)
gtest_discover_tests(test_gazebo_sim_link PROPERTIES TIMEOUT 30)

# 2. C++ codec against golden_frames.json (derived independently from PROTOCOL.md).
add_executable(test_gazebo_sim_golden gazebo_sim_golden_tests.cpp)
target_compile_definitions(test_gazebo_sim_golden PRIVATE
    GAZEBO_SIM_GOLDEN_FRAMES="${CMAKE_SOURCE_DIR}/sim/robot-gz-sim/cpp/tests/golden_frames.json"
)
target_link_libraries(test_gazebo_sim_golden PRIVATE
    gazebo_sim_link_client nlohmann_json::nlohmann_json number_parse GTest::gtest_main)
gtest_discover_tests(test_gazebo_sim_golden PROPERTIES TIMEOUT 30)

# 3. Independent STL-27L & WT901 serial wire encoders + text pin + end-to-end PTY bridge into real drivers.
add_executable(test_gazebo_serial_bridge
    gazebo_serial_wire_tests.cpp
    gazebo_serial_pty_tests.cpp
)
target_compile_definitions(test_gazebo_serial_bridge PRIVATE
    GAZEBO_REPO_ROOT="${CMAKE_SOURCE_DIR}"
)
target_link_libraries(test_gazebo_serial_bridge PRIVATE
    gazebo_serial_emu stl27l_lib wt901_lib imu_driver PkgConfig::LIBZMQ number_parse spdlog::spdlog
    agent_drive_test_support GTest::gtest_main Threads::Threads)
gtest_discover_tests(test_gazebo_serial_bridge PROPERTIES TIMEOUT 30)

# 4. Optional GazeboLidarDriver + factory seam (and GazeboCamera when camera_sources target is defined).
add_executable(test_gazebo_lidar_driver gazebo_lidar_driver_tests.cpp)
target_link_libraries(test_gazebo_lidar_driver PRIVATE
    gazebo_sim_lidar lidar_factory PkgConfig::LIBZMQ number_parse spdlog::spdlog agent_drive_test_support
    GTest::gtest_main Threads::Threads)
if(TARGET gazebo_sim_camera)
    target_link_libraries(test_gazebo_lidar_driver PRIVATE gazebo_sim_camera)
    target_compile_definitions(test_gazebo_lidar_driver PRIVATE GAZEBO_SIM_HAS_CAMERA_SOURCES=1)

    add_executable(test_gazebo_depth_sdk_camera
        gazebo_depth_sdk_camera_tests.cpp
        ${CMAKE_SOURCE_DIR}/app/collision/DepthImage.cpp
    )
    target_link_libraries(test_gazebo_depth_sdk_camera PRIVATE
        gazebo_sim_camera PkgConfig::LIBZMQ number_parse spdlog::spdlog agent_drive_test_support
        GTest::gtest_main Threads::Threads)
    gtest_discover_tests(test_gazebo_depth_sdk_camera PROPERTIES TIMEOUT 30)
endif()
gtest_discover_tests(test_gazebo_lidar_driver PROPERTIES TIMEOUT 30)

# 5. Optional GazeboImuSource + factory seam.
add_executable(test_gazebo_imu_source gazebo_imu_source_tests.cpp)
target_link_libraries(test_gazebo_imu_source PRIVATE
    imu_driver gazebo_sim_link yaml_read PkgConfig::LIBZMQ number_parse spdlog::spdlog agent_drive_test_support
    GTest::gtest_main Threads::Threads)
gtest_discover_tests(test_gazebo_imu_source PROPERTIES TIMEOUT 30)

# 6. Optional GazeboMotorStack + motor_backend seam.
add_executable(test_gazebo_motor gazebo_motor_tests.cpp)
target_include_directories(test_gazebo_motor PRIVATE
    ${CMAKE_SOURCE_DIR}/sim/robot-gz-sim/policy/include
)
target_link_libraries(test_gazebo_motor PRIVATE
    gazebo_sim_motor motor_backend PkgConfig::LIBZMQ number_parse agent_drive_test_support
    GTest::gtest_main Threads::Threads)
gtest_discover_tests(test_gazebo_motor PROPERTIES TIMEOUT 30)

# 6b. Optional GazeboManipulator driver, loopback allowlist, FR5 3-pose FK pin, and observe-only pin red test.
add_executable(test_gazebo_arm_driver gazebo_arm_driver_tests.cpp)
target_link_libraries(test_gazebo_arm_driver PRIVATE
    manipulator_driver_gazebo robot_manipulator gazebo_sim_link_client PkgConfig::LIBZMQ spdlog::spdlog
    GTest::gtest_main Threads::Threads)
gtest_discover_tests(test_gazebo_arm_driver PROPERTIES TIMEOUT 30)

# 7. Live hardware-mode link smoke binary (invoked against a live simulator + loopback UDS relay).
add_executable(gazebo_live_link_smoke gazebo_live_link_smoke.cpp)
target_link_libraries(gazebo_live_link_smoke PRIVATE
    gazebo_sim_lidar lidar_factory imu_driver wt901_lib stl27l_lib
    gazebo_sim_motor motor_backend yaml_read number_parse
    spdlog::spdlog agent_drive_test_support Threads::Threads)

# 7b. Standalone zero-ROS C++ stop-bound oracle (compared against stop_bound_policy.py in ctest).
add_executable(gazebo_stop_bound_oracle ${CMAKE_SOURCE_DIR}/sim/robot-gz-sim/cpp/tests/gazebo_stop_bound_oracle.cpp)
target_include_directories(gazebo_stop_bound_oracle PRIVATE
    ${CMAKE_SOURCE_DIR}/sim/robot-gz-sim/policy/include
)

# 8. Standalone Python unit tests for relay, port census, SDF guard, GPU preflight, teardown, and stop-bound oracle.
agent_drive_add_python_test(
    NAME gazebo_sim_tcp_uds_relay_test
    SCRIPT ${CMAKE_SOURCE_DIR}/sim/robot-gz-sim/scripts/tests/test_tcp_uds_relay.py
)
agent_drive_add_python_test(
    NAME gazebo_sim_loopback_ports_test
    SCRIPT ${CMAKE_SOURCE_DIR}/sim/robot-gz-sim/scripts/tests/test_check_loopback_ports.py
)
agent_drive_add_python_test(
    NAME gazebo_sim_world_primitives_test
    SCRIPT ${CMAKE_SOURCE_DIR}/sim/robot-gz-sim/scripts/tests/test_check_world_primitives.py
)
agent_drive_add_python_test(
    NAME gazebo_sim_gpu_preflight_test
    SCRIPT ${CMAKE_SOURCE_DIR}/sim/robot-gz-sim/scripts/tests/test_sim_gpu_preflight.py
)
agent_drive_add_python_test(
    NAME gazebo_sim_robot_gpu_default_test
    SCRIPT ${CMAKE_CURRENT_SOURCE_DIR}/test_run_gazebo_robot_gpu_default.py
)
agent_drive_add_python_test(
    NAME gazebo_sim_compare_teardown_test
    SCRIPT ${CMAKE_SOURCE_DIR}/sim/robot-gz-sim/scripts/tests/test_compare_headless_gui.py
)
agent_drive_add_python_test(
    NAME gazebo_sim_arm_amr_fk_test
    SCRIPT ${CMAKE_SOURCE_DIR}/sim/robot-gz-sim/scripts/tests/test_arm_amr_fk.py
)
agent_drive_add_python_test(
    NAME gazebo_sim_meshes_law
    SCRIPT ${CMAKE_SOURCE_DIR}/sim/robot-gz-sim/scripts/checks/check_gazebo_sim_meshes.py
    ARGS --module-root ${CMAKE_SOURCE_DIR}/sim/robot-gz-sim
)
agent_drive_add_python_test(
    NAME gazebo_sim_meshes_law_selftest
    SCRIPT ${CMAKE_SOURCE_DIR}/sim/robot-gz-sim/scripts/checks/check_gazebo_sim_meshes.py
    ARGS --module-root ${CMAKE_SOURCE_DIR}/sim/robot-gz-sim --selftest
)
agent_drive_add_python_test(
    NAME gazebo_sim_model_conformance_test
    SCRIPT ${CMAKE_CURRENT_SOURCE_DIR}/test_gazebo_model_conformance.py
)
agent_drive_add_python_test(
    NAME gazebo_sim_adapter_camera_guard_test
    SCRIPT ${CMAKE_CURRENT_SOURCE_DIR}/test_adapter_cmake_camera_guard.py
)
agent_drive_add_python_test(
    NAME gazebo_sim_rolltainer_maps_test
    SCRIPT ${CMAKE_CURRENT_SOURCE_DIR}/test_rolltainer_maps.py
)
agent_drive_add_python_test(
    NAME gazebo_sim_user_scripts_adapter_test
    SCRIPT ${CMAKE_CURRENT_SOURCE_DIR}/test_user_scripts_adapter.py
)
if(TARGET gazebo_stop_bound_oracle)
    agent_drive_add_python_test(
        NAME gazebo_sim_stop_bound_test
        SCRIPT ${CMAKE_SOURCE_DIR}/sim/robot-gz-sim/scripts/tests/test_stop_bound.py
        ARGS --cpp-oracle $<TARGET_FILE:gazebo_stop_bound_oracle>
    )
endif()
