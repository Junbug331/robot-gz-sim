# gazebo_sim_link_client: standalone ROS-free GZS1 wire codec (PROTOCOL.md) and ZeroMQ client sockets.
# Needs libzmq (pkg-config) and cppzmq (zmq.hpp); standalone tests need installed GoogleTest and spdlog.

cmake_minimum_required(VERSION 3.21)
project(gazebo_sim_link_client VERSION 1.0.0 LANGUAGES CXX)

option(GAZEBO_SIM_BUILD_TESTS "Build gazebo_sim standalone tests" ON)

if(NOT TARGET PkgConfig::LIBZMQ)
    find_package(PkgConfig REQUIRED)
    pkg_check_modules(LIBZMQ REQUIRED IMPORTED_TARGET libzmq)
endif()

find_package(Threads REQUIRED)

add_library(gazebo_sim_link_client STATIC
    src/GazeboSimLinkMessages.cpp
    src/GazeboSimLinkSockets.cpp
    src/Stl27lPacketPacer.cpp
    src/WheelStateClockAndFaultTracker.cpp
)
target_include_directories(gazebo_sim_link_client PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_features(gazebo_sim_link_client PUBLIC cxx_std_17)
target_link_libraries(gazebo_sim_link_client PRIVATE PkgConfig::LIBZMQ PUBLIC Threads::Threads)

if(PROJECT_IS_TOP_LEVEL)
    enable_testing()
endif()

if(GAZEBO_SIM_BUILD_TESTS)
    if(NOT TARGET GTest::gtest_main)
        find_package(GTest REQUIRED)
    endif()
    if(NOT TARGET spdlog::spdlog)
        find_package(spdlog REQUIRED)
    endif()
    include(GoogleTest)

    if(PROJECT_IS_TOP_LEVEL OR gazebo_sim_IS_TOP_LEVEL)
        add_executable(test_gazebo_sim_link_client
            tests/gazebo_sim_link_messages_tests.cpp
            tests/gazebo_sim_link_sockets_tests.cpp
        )
        target_link_libraries(test_gazebo_sim_link_client PRIVATE
            gazebo_sim_link_client PkgConfig::LIBZMQ GTest::gtest_main)
        gtest_discover_tests(test_gazebo_sim_link_client PROPERTIES TIMEOUT 30)

        add_executable(gazebo_stop_bound_oracle
            tests/gazebo_stop_bound_oracle.cpp
        )
        target_compile_features(gazebo_stop_bound_oracle PRIVATE cxx_std_17)
        target_include_directories(gazebo_stop_bound_oracle PRIVATE
            "${CMAKE_CURRENT_SOURCE_DIR}/../policy/include"
        )
    endif()

    add_executable(test_gazebo_sim_link_golden
        tests/gazebo_sim_link_golden_tests.cpp
    )
    target_compile_features(test_gazebo_sim_link_golden PRIVATE cxx_std_17)
    target_compile_definitions(test_gazebo_sim_link_golden PRIVATE
        GAZEBO_SIM_GOLDEN_FRAMES="${CMAKE_CURRENT_SOURCE_DIR}/tests/golden_frames.json"
    )
    target_link_libraries(test_gazebo_sim_link_golden PRIVATE
        gazebo_sim_link_client GTest::gtest_main)
    add_test(NAME test_gazebo_sim_link_golden COMMAND test_gazebo_sim_link_golden)

    add_executable(test_gazebo_sim_link_ext_messages
        tests/test_gazebo_sim_link_ext_messages.cpp
    )
    target_compile_features(test_gazebo_sim_link_ext_messages PRIVATE cxx_std_17)
    target_link_libraries(test_gazebo_sim_link_ext_messages PRIVATE
        gazebo_sim_link_client GTest::gtest_main)
    add_test(NAME test_gazebo_sim_link_ext_messages COMMAND test_gazebo_sim_link_ext_messages)

    add_executable(test_orgo_deck
        tests/test_orgo_deck.cpp
        orgo_lift/OrgoDeckController.cpp
    )
    target_compile_features(test_orgo_deck PRIVATE cxx_std_17)
    target_compile_definitions(test_orgo_deck PRIVATE
        ORGO30_GOLDEN_FRAMES_JSON="${CMAKE_CURRENT_SOURCE_DIR}/tests/orgo30_golden_frames.json"
    )
    target_link_libraries(test_orgo_deck PRIVATE spdlog::spdlog GTest::gtest_main)
    add_test(NAME test_orgo_deck COMMAND test_orgo_deck)

    add_executable(test_walking_person_trajectory
        tests/test_walking_person_trajectory.cpp
    )
    target_compile_features(test_walking_person_trajectory PRIVATE cxx_std_17)
    target_include_directories(test_walking_person_trajectory PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../policy/include"
    )
    target_link_libraries(test_walking_person_trajectory PRIVATE GTest::gtest_main)
    add_test(NAME gazebo_sim_walking_person_trajectory_test COMMAND test_walking_person_trajectory)

    add_executable(test_depth_camera_raycaster
        tests/test_depth_camera_raycaster.cpp
    )
    target_compile_features(test_depth_camera_raycaster PRIVATE cxx_std_17)
    target_include_directories(test_depth_camera_raycaster PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../policy/include"
    )
    target_link_libraries(test_depth_camera_raycaster PRIVATE GTest::gtest_main)
    add_test(NAME gazebo_sim_depth_camera_raycaster_test COMMAND test_depth_camera_raycaster)

    add_executable(test_swept_lidar_noise_model
        tests/test_swept_lidar_noise_model.cpp
    )
    target_compile_features(test_swept_lidar_noise_model PRIVATE cxx_std_17)
    target_include_directories(test_swept_lidar_noise_model PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../policy/include"
    )
    target_link_libraries(test_swept_lidar_noise_model PRIVATE GTest::gtest_main)
    add_test(NAME gazebo_sim_swept_lidar_noise_model_test COMMAND test_swept_lidar_noise_model)

    add_executable(test_diff_drive_odom_noise_model
        tests/test_diff_drive_odom_noise_model.cpp
    )
    target_compile_features(test_diff_drive_odom_noise_model PRIVATE cxx_std_17)
    target_include_directories(test_diff_drive_odom_noise_model PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../policy/include"
    )
    target_link_libraries(test_diff_drive_odom_noise_model PRIVATE GTest::gtest_main)
    add_test(NAME gazebo_sim_diff_drive_odom_noise_model_test COMMAND test_diff_drive_odom_noise_model)

    add_executable(test_async_wheel_clock_model
        tests/test_async_wheel_clock_model.cpp
    )
    target_compile_features(test_async_wheel_clock_model PRIVATE cxx_std_17)
    target_include_directories(test_async_wheel_clock_model PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../policy/include"
    )
    target_link_libraries(test_async_wheel_clock_model PRIVATE GTest::gtest_main)
    add_test(NAME gazebo_sim_async_wheel_clock_model_test COMMAND test_async_wheel_clock_model)

    add_executable(test_battery_and_hold_policy
        tests/test_battery_and_hold_policy.cpp
    )
    target_compile_features(test_battery_and_hold_policy PRIVATE cxx_std_17)
    target_include_directories(test_battery_and_hold_policy PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../policy/include"
    )
    target_link_libraries(test_battery_and_hold_policy PRIVATE GTest::gtest_main)
    add_test(NAME gazebo_sim_battery_and_hold_policy_test COMMAND test_battery_and_hold_policy)

    add_executable(test_wheel_speed_torque_controller
        tests/test_wheel_speed_torque_controller.cpp
    )
    target_compile_features(test_wheel_speed_torque_controller PRIVATE cxx_std_17)
    target_include_directories(test_wheel_speed_torque_controller PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../policy/include"
    )
    target_link_libraries(test_wheel_speed_torque_controller PRIVATE GTest::gtest_main)
    add_test(NAME gazebo_sim_wheel_speed_torque_controller_test COMMAND test_wheel_speed_torque_controller)

    add_executable(test_sim_rate_scaler
        tests/test_sim_rate_scaler.cpp
    )
    target_compile_features(test_sim_rate_scaler PRIVATE cxx_std_17)
    target_include_directories(test_sim_rate_scaler PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../policy/include"
    )
    target_link_libraries(test_sim_rate_scaler PRIVATE GTest::gtest_main)
    add_test(NAME gazebo_sim_rate_scaler_test COMMAND test_sim_rate_scaler)

    add_executable(test_lidar_acquisition_timing
        tests/test_lidar_acquisition_timing.cpp
    )
    target_compile_features(test_lidar_acquisition_timing PRIVATE cxx_std_17)
    target_include_directories(test_lidar_acquisition_timing PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../policy/include"
    )
    target_link_libraries(test_lidar_acquisition_timing PRIVATE GTest::gtest_main)
    add_test(NAME gazebo_sim_lidar_acquisition_timing_test COMMAND test_lidar_acquisition_timing)

    add_executable(test_imu_noise_model
        tests/test_imu_noise_model.cpp
    )
    target_compile_features(test_imu_noise_model PRIVATE cxx_std_17)
    target_include_directories(test_imu_noise_model PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../policy/include"
    )
    target_link_libraries(test_imu_noise_model PRIVATE GTest::gtest_main)
    add_test(NAME gazebo_sim_imu_noise_model_test COMMAND test_imu_noise_model)

    add_executable(test_camera_lens_distortion
        tests/test_camera_lens_distortion.cpp
    )
    target_compile_features(test_camera_lens_distortion PRIVATE cxx_std_17)
    target_include_directories(test_camera_lens_distortion PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../policy/include"
    )
    target_link_libraries(test_camera_lens_distortion PRIVATE GTest::gtest_main)
    add_test(NAME gazebo_sim_camera_lens_distortion_test COMMAND test_camera_lens_distortion)

    add_executable(test_fisheye_camera_remap
        tests/test_fisheye_camera_remap.cpp
    )
    target_compile_features(test_fisheye_camera_remap PRIVATE cxx_std_17)
    target_include_directories(test_fisheye_camera_remap PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../policy/include"
    )
    target_link_libraries(test_fisheye_camera_remap PRIVATE GTest::gtest_main)
    add_test(NAME gazebo_sim_fisheye_camera_remap_test COMMAND test_fisheye_camera_remap)

    add_executable(test_sporadic_dropout_model
        tests/test_sporadic_dropout_model.cpp
    )
    target_compile_features(test_sporadic_dropout_model PRIVATE cxx_std_17)
    target_include_directories(test_sporadic_dropout_model PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../policy/include"
    )
    target_link_libraries(test_sporadic_dropout_model PRIVATE GTest::gtest_main)
    add_test(NAME gazebo_sim_sporadic_dropout_model_test COMMAND test_sporadic_dropout_model)

    add_executable(test_arm_kinematics_and_encoder
        tests/test_arm_kinematics_and_encoder.cpp
    )
    target_compile_features(test_arm_kinematics_and_encoder PRIVATE cxx_std_17)
    target_include_directories(test_arm_kinematics_and_encoder PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../policy/include"
    )
    target_link_libraries(test_arm_kinematics_and_encoder PRIVATE GTest::gtest_main)
    add_test(NAME gazebo_sim_arm_kinematics_and_encoder_test COMMAND test_arm_kinematics_and_encoder)

    add_executable(test_arm_trajectory_policy
        ../plugins/tests/test_arm_trajectory_policy.cpp
    )
    target_compile_features(test_arm_trajectory_policy PRIVATE cxx_std_17)
    target_include_directories(test_arm_trajectory_policy PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../policy/include"
    )
    target_link_libraries(test_arm_trajectory_policy PRIVATE GTest::gtest_main)
    add_test(NAME gazebo_sim_arm_trajectory_policy_test COMMAND test_arm_trajectory_policy)

    add_executable(test_arm_torque_controller
        tests/test_arm_torque_controller.cpp
    )
    target_compile_features(test_arm_torque_controller PRIVATE cxx_std_17)
    target_include_directories(test_arm_torque_controller PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../policy/include"
    )
    target_link_libraries(test_arm_torque_controller PRIVATE GTest::gtest_main)
    add_test(NAME gazebo_sim_arm_torque_controller_test COMMAND test_arm_torque_controller)

    add_executable(test_ros2_diff_drive_adapter_policy
        tests/test_ros2_diff_drive_adapter_policy.cpp
    )
    target_compile_features(test_ros2_diff_drive_adapter_policy PRIVATE cxx_std_17)
    target_include_directories(test_ros2_diff_drive_adapter_policy PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../policy/include"
    )
    target_link_libraries(test_ros2_diff_drive_adapter_policy PRIVATE GTest::gtest_main)
    add_test(NAME gazebo_sim_ros2_diff_drive_adapter_policy_test COMMAND test_ros2_diff_drive_adapter_policy)

    add_executable(test_ros2_camera_and_arm_policy
        tests/test_ros2_camera_and_arm_policy.cpp
    )
    target_compile_features(test_ros2_camera_and_arm_policy PRIVATE cxx_std_17)
    target_include_directories(test_ros2_camera_and_arm_policy PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../policy/include"
    )
    target_link_libraries(test_ros2_camera_and_arm_policy PRIVATE GTest::gtest_main)
    add_test(NAME gazebo_sim_ros2_camera_and_arm_policy_test COMMAND test_ros2_camera_and_arm_policy)

    add_executable(test_stereo_depth_noise_model
        tests/test_stereo_depth_noise_model.cpp
    )
    target_compile_features(test_stereo_depth_noise_model PRIVATE cxx_std_17)
    target_include_directories(test_stereo_depth_noise_model PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../policy/include"
    )
    target_link_libraries(test_stereo_depth_noise_model PRIVATE GTest::gtest_main)
    add_test(NAME gazebo_sim_stereo_depth_noise_model_test COMMAND test_stereo_depth_noise_model)

    add_executable(test_primitive_raycaster_parity
        tests/test_primitive_raycaster_parity.cpp
    )
    target_compile_features(test_primitive_raycaster_parity PRIVATE cxx_std_17)
    target_include_directories(test_primitive_raycaster_parity PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../policy/include"
    )
    target_link_libraries(test_primitive_raycaster_parity PRIVATE GTest::gtest_main)
    add_test(NAME gazebo_sim_primitive_raycaster_parity_test COMMAND test_primitive_raycaster_parity)

    add_executable(test_tb3_arm_and_gripper
        tests/test_tb3_arm_and_gripper.cpp
    )
    target_compile_features(test_tb3_arm_and_gripper PRIVATE cxx_std_17)
    target_include_directories(test_tb3_arm_and_gripper PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../policy/include"
    )
    target_link_libraries(test_tb3_arm_and_gripper PRIVATE GTest::gtest_main)
    add_test(NAME gazebo_sim_tb3_arm_and_gripper_test COMMAND test_tb3_arm_and_gripper)

    add_executable(test_gzs1_gripper_codec
        tests/test_gzs1_gripper_codec.cpp
    )
    target_compile_features(test_gzs1_gripper_codec PRIVATE cxx_std_17)
    target_link_libraries(test_gzs1_gripper_codec PRIVATE
        gazebo_sim_link_client GTest::gtest_main)
    add_test(NAME gazebo_sim_gzs1_gripper_codec_test COMMAND test_gzs1_gripper_codec)

    add_executable(test_contact_monitor
        tests/test_contact_monitor.cpp
    )
    target_compile_features(test_contact_monitor PRIVATE cxx_std_17)
    target_include_directories(test_contact_monitor PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../policy/include"
    )
    target_link_libraries(test_contact_monitor PRIVATE GTest::gtest_main)
    add_test(NAME gazebo_sim_contact_monitor_test COMMAND test_contact_monitor)

    add_executable(test_hot_path_optimizations
        tests/test_hot_path_optimizations.cpp
    )
    target_compile_features(test_hot_path_optimizations PRIVATE cxx_std_17)
    target_include_directories(test_hot_path_optimizations PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../policy/include"
    )
    target_link_libraries(test_hot_path_optimizations PRIVATE GTest::gtest_main)
    add_test(NAME gazebo_sim_hot_path_optimizations_test COMMAND test_hot_path_optimizations)

    add_executable(test_lidar_surface_texture
        tests/test_lidar_surface_texture.cpp
    )
    target_compile_features(test_lidar_surface_texture PRIVATE cxx_std_17)
    target_include_directories(test_lidar_surface_texture PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../policy/include"
    )
    target_link_libraries(test_lidar_surface_texture PRIVATE GTest::gtest_main)
    add_test(NAME gazebo_sim_lidar_surface_texture_test COMMAND test_lidar_surface_texture)

    add_executable(test_perf_wave2
        tests/test_perf_wave2.cpp
    )
    target_compile_features(test_perf_wave2 PRIVATE cxx_std_17)
    target_include_directories(test_perf_wave2 PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../policy/include"
    )
    target_link_libraries(test_perf_wave2 PRIVATE GTest::gtest_main)
    add_test(NAME gazebo_sim_perf_wave2_test COMMAND test_perf_wave2)

    add_executable(test_wheel_cmd_trace
        tests/test_wheel_cmd_trace.cpp
    )
    target_compile_features(test_wheel_cmd_trace PRIVATE cxx_std_17)
    target_include_directories(test_wheel_cmd_trace PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/../policy/include
    )
    target_link_libraries(test_wheel_cmd_trace PRIVATE GTest::gtest_main)
    add_test(NAME gazebo_sim_wheel_cmd_trace_test COMMAND test_wheel_cmd_trace)

    add_executable(test_stl27l_packet_pacer
        tests/test_stl27l_packet_pacer.cpp
    )
    target_compile_features(test_stl27l_packet_pacer PRIVATE cxx_std_17)
    target_link_libraries(test_stl27l_packet_pacer PRIVATE
        gazebo_sim_link_client GTest::gtest_main)
    add_test(NAME gazebo_sim_stl27l_packet_pacer_test COMMAND test_stl27l_packet_pacer)

    add_executable(test_wheel_clock_and_fault_tracker
        tests/test_wheel_clock_and_fault_tracker.cpp
    )
    target_compile_features(test_wheel_clock_and_fault_tracker PRIVATE cxx_std_17)
    target_link_libraries(test_wheel_clock_and_fault_tracker PRIVATE
        gazebo_sim_link_client GTest::gtest_main)
    add_test(NAME gazebo_sim_wheel_clock_and_fault_tracker_test COMMAND test_wheel_clock_and_fault_tracker)

    add_executable(test_arm_self_collision_guard
        ../plugins/tests/test_arm_self_collision.cpp
    )
    target_compile_features(test_arm_self_collision_guard PRIVATE cxx_std_17)
    target_include_directories(test_arm_self_collision_guard PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../policy/include"
        "${CMAKE_CURRENT_SOURCE_DIR}/../plugins/gazebo_arm"
    )
    target_link_libraries(test_arm_self_collision_guard PRIVATE GTest::gtest_main)
    add_test(NAME gazebo_sim_arm_self_collision_guard_test COMMAND test_arm_self_collision_guard)

    add_executable(test_sim_clock_and_lockstep
        tests/test_sim_clock_and_lockstep.cpp
    )
    target_compile_features(test_sim_clock_and_lockstep PRIVATE cxx_std_17)
    target_include_directories(test_sim_clock_and_lockstep PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/include"
        "${CMAKE_CURRENT_SOURCE_DIR}/../policy/include"
    )
    target_link_libraries(test_sim_clock_and_lockstep PRIVATE GTest::gtest_main)
    add_test(NAME gazebo_sim_clock_and_lockstep_test COMMAND test_sim_clock_and_lockstep)

    add_executable(test_short_echo_model
        ../plugins/tests/test_short_echo_model.cpp
    )
    target_compile_features(test_short_echo_model PRIVATE cxx_std_17)
    target_include_directories(test_short_echo_model PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../policy/include"
    )
    target_link_libraries(test_short_echo_model PRIVATE GTest::gtest_main)
    add_test(NAME gazebo_sim_short_echo_model_test COMMAND test_short_echo_model)

    add_executable(test_tim571_phasor_edge_model
        ../plugins/tests/test_tim571_phasor_edge_model.cpp
    )
    target_compile_features(test_tim571_phasor_edge_model PRIVATE cxx_std_17)
    target_include_directories(test_tim571_phasor_edge_model PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../policy/include"
    )
    target_link_libraries(test_tim571_phasor_edge_model PRIVATE GTest::gtest_main)
    add_test(NAME gazebo_sim_tim571_phasor_edge_model_test COMMAND test_tim571_phasor_edge_model)
endif()
