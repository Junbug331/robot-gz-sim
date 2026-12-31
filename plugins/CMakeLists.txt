cmake_minimum_required(VERSION 3.21)
project(gazebo_sim_plugins LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(gazebo_sim_policy REQUIRED)
find_package(gz_sim_vendor QUIET)
find_package(gz_plugin_vendor QUIET)
find_package(gz_transport_vendor QUIET)
find_package(gz_msgs_vendor QUIET)
find_package(gz_math_vendor QUIET)
find_package(gz_common_vendor QUIET)
find_package(sdformat_vendor QUIET)

find_package(gz-sim REQUIRED)
find_package(gz-plugin REQUIRED COMPONENTS register)
find_package(gz-transport REQUIRED)
find_package(gz-msgs REQUIRED)
find_package(gz-math REQUIRED)
find_package(gz-common REQUIRED)
find_package(sdformat REQUIRED)

find_package(spdlog REQUIRED)

# Plain helper to register a Gazebo Sim system plugin with standard flags and install rule.
function(gazebo_sim_add_plugin target)
    cmake_parse_arguments(ARG "" "" "SOURCES;INCLUDES;LIBS" ${ARGN})
    add_library(${target} SHARED ${ARG_SOURCES})
    if(ARG_INCLUDES)
        target_include_directories(${target} PRIVATE ${ARG_INCLUDES})
    endif()
    target_link_libraries(${target} PRIVATE ${ARG_LIBS})
    target_compile_options(${target} PRIVATE -Wall -Wextra -Werror=switch)
    install(TARGETS ${target} LIBRARY DESTINATION lib)
endfunction()

gazebo_sim_add_plugin(SweptLidarPlugin
    SOURCES
        swept_lidar/SweptLidarWorldCache.cpp
        swept_lidar/SweptLidarRaycaster.cpp
        swept_lidar/SweptLidarPlugin.cpp
    INCLUDES
        ${CMAKE_CURRENT_SOURCE_DIR}/swept_lidar
    LIBS
        gazebo_sim_policy::gazebo_sim_policy
        gz-sim::gz-sim gz-plugin::register gz-transport::gz-transport
        gz-msgs::gz-msgs gz-math::gz-math gz-common::gz-common sdformat::sdformat
)

gazebo_sim_add_plugin(DiffDriveFidelityPlugin
    SOURCES
        diff_drive_fidelity/DiffDriveEncoderModel.cpp
        diff_drive_fidelity/DiffDriveFidelityConfig.cpp
        diff_drive_fidelity/DiffDriveFidelityFaults.cpp
        diff_drive_fidelity/DiffDriveFidelityPlugin.cpp
    INCLUDES
        ${CMAKE_CURRENT_SOURCE_DIR}/diff_drive_fidelity
    LIBS
        gazebo_sim_policy::gazebo_sim_policy
        gz-sim::gz-sim gz-plugin::register gz-transport::gz-transport
        gz-msgs::gz-msgs gz-math::gz-math gz-common::gz-common sdformat::sdformat
)

gazebo_sim_add_plugin(BodyDisturbancePlugin
    SOURCES
        body_disturbance/BodyDisturbancePlugin.cpp
    INCLUDES
        ${CMAKE_CURRENT_SOURCE_DIR}/body_disturbance
    LIBS
        gazebo_sim_policy::gazebo_sim_policy
        gz-sim::gz-sim gz-plugin::register gz-transport::gz-transport
        gz-msgs::gz-msgs gz-math::gz-math gz-common::gz-common sdformat::sdformat
)

gazebo_sim_add_plugin(OrgoDeckPlugin
    SOURCES
        orgo_lift/OrgoDeckPlugin.cpp
        ../cpp/orgo_lift/OrgoDeckController.cpp
    INCLUDES
        ../cpp/orgo_lift
    LIBS
        gz-sim::gz-sim gz-plugin::register spdlog::spdlog
)

gazebo_sim_add_plugin(Gzs1ArmPlugin
    SOURCES gazebo_arm/Gzs1ArmPlugin.cpp
    INCLUDES ${CMAKE_CURRENT_SOURCE_DIR}/gazebo_arm
    LIBS
        gazebo_sim_policy::gazebo_sim_policy
        gz-sim::gz-sim gz-plugin::register gz-transport::gz-transport
        gz-msgs::gz-msgs gz-common::gz-common sdformat::sdformat
)

gazebo_sim_add_plugin(Gzs1GripperPlugin
    SOURCES gazebo_gripper/Gzs1GripperPlugin.cpp
    INCLUDES ${CMAKE_CURRENT_SOURCE_DIR}/gazebo_gripper
    LIBS
        gazebo_sim_policy::gazebo_sim_policy
        gz-sim::gz-sim gz-plugin::register gz-transport::gz-transport
        gz-msgs::gz-msgs gz-common::gz-common sdformat::sdformat
)

gazebo_sim_add_plugin(WalkingPersonPlugin
    SOURCES
        walking_person/WalkingPersonPlugin.cpp
        walking_person/WalkingPersonPluginTracking.cpp
    LIBS
        gazebo_sim_policy::gazebo_sim_policy
        gz-sim::gz-sim gz-plugin::register gz-transport::gz-transport
        gz-msgs::gz-msgs gz-math::gz-math sdformat::sdformat spdlog::spdlog
)

gazebo_sim_add_plugin(DepthCameraPlugin
    SOURCES depth_camera/DepthCameraPlugin.cpp
    INCLUDES ${CMAKE_CURRENT_SOURCE_DIR}/depth_camera
    LIBS
        gazebo_sim_policy::gazebo_sim_policy
        gz-sim::gz-sim gz-plugin::register gz-transport::gz-transport
        gz-msgs::gz-msgs gz-math::gz-math sdformat::sdformat spdlog::spdlog
)

gazebo_sim_add_plugin(FisheyeCameraPlugin
    SOURCES fisheye_camera/FisheyeCameraPlugin.cpp
    LIBS
        gazebo_sim_policy::gazebo_sim_policy
        gz-sim::gz-sim gz-plugin::register gz-transport::gz-transport
        gz-msgs::gz-msgs sdformat::sdformat spdlog::spdlog
)

gazebo_sim_add_plugin(CasterCantTorquePlugin
    SOURCES caster_cant/CasterCantTorquePlugin.cpp
    LIBS
        gazebo_sim_policy::gazebo_sim_policy
        gz-sim::gz-sim gz-plugin::register sdformat::sdformat
)

gazebo_sim_add_plugin(CameraCablePlugin
    SOURCES camera_cable/CameraCablePlugin.cpp
    LIBS
        gazebo_sim_policy::gazebo_sim_policy
        gz-sim::gz-sim gz-plugin::register gz-math::gz-math gz-common::gz-common sdformat::sdformat
)

gazebo_sim_add_plugin(ContactMonitorPlugin
    SOURCES contact_monitor/ContactMonitorPlugin.cpp
    INCLUDES ${CMAKE_CURRENT_SOURCE_DIR}/contact_monitor
    LIBS
        gazebo_sim_policy::gazebo_sim_policy
        gz-sim::gz-sim gz-plugin::register gz-transport::gz-transport
        gz-msgs::gz-msgs gz-common::gz-common sdformat::sdformat
)

include(CTest)
if(BUILD_TESTING)
    find_package(GTest REQUIRED)
    add_executable(test_orgo_deck ../cpp/tests/test_orgo_deck.cpp ../cpp/orgo_lift/OrgoDeckController.cpp)
    target_compile_definitions(test_orgo_deck PRIVATE
        ORGO30_GOLDEN_FRAMES_JSON="${CMAKE_CURRENT_SOURCE_DIR}/../cpp/tests/orgo30_golden_frames.json"
    )
    target_link_libraries(test_orgo_deck PRIVATE spdlog::spdlog GTest::gtest_main)
    target_compile_options(test_orgo_deck PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_orgo_deck COMMAND test_orgo_deck)

    add_executable(test_watchdog_policy
        tests/test_watchdog_policy.cpp
    )
    target_link_libraries(test_watchdog_policy PRIVATE
        gazebo_sim_policy::gazebo_sim_policy
        GTest::gtest_main
    )
    target_compile_options(test_watchdog_policy PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_watchdog_policy COMMAND test_watchdog_policy)

    add_executable(test_camera_cable
        tests/test_camera_cable.cpp
    )
    target_link_libraries(test_camera_cable PRIVATE
        gazebo_sim_policy::gazebo_sim_policy
        GTest::gtest_main
    )
    target_compile_options(test_camera_cable PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_camera_cable COMMAND test_camera_cable)

    add_executable(test_arm_trajectory_policy
        tests/test_arm_trajectory_policy.cpp
    )
    target_link_libraries(test_arm_trajectory_policy PRIVATE
        gazebo_sim_policy::gazebo_sim_policy
        GTest::gtest_main
    )
    target_compile_options(test_arm_trajectory_policy PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_arm_trajectory_policy COMMAND test_arm_trajectory_policy)

    add_executable(test_arm_torque_controller
        ../cpp/tests/test_arm_torque_controller.cpp
    )
    target_link_libraries(test_arm_torque_controller PRIVATE
        gazebo_sim_policy::gazebo_sim_policy
        GTest::gtest_main
    )
    target_compile_options(test_arm_torque_controller PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_arm_torque_controller COMMAND test_arm_torque_controller)

    add_executable(test_arm_self_collision
        tests/test_arm_self_collision.cpp
    )
    target_compile_definitions(test_arm_self_collision PRIVATE GAZEBO_SIM_TEST_WITH_GZ_PLUGIN=1)
    target_include_directories(test_arm_self_collision PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/gazebo_arm
    )
    target_link_libraries(test_arm_self_collision PRIVATE
        Gzs1ArmPlugin
        gazebo_sim_policy::gazebo_sim_policy
        gz-sim::gz-sim
        gz-msgs::gz-msgs
        gz-transport::gz-transport
        sdformat::sdformat
        GTest::gtest_main
    )
    target_compile_options(test_arm_self_collision PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_arm_self_collision COMMAND test_arm_self_collision)

    add_executable(test_walking_person_trajectory
        ../cpp/tests/test_walking_person_trajectory.cpp
    )
    target_link_libraries(test_walking_person_trajectory PRIVATE
        gazebo_sim_policy::gazebo_sim_policy
        GTest::gtest_main
    )
    target_compile_options(test_walking_person_trajectory PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_walking_person_trajectory COMMAND test_walking_person_trajectory)

    add_executable(test_walking_person_yield
        tests/test_walking_person_yield.cpp
    )
    target_link_libraries(test_walking_person_yield PRIVATE
        gazebo_sim_policy::gazebo_sim_policy
        GTest::gtest_main
    )
    target_compile_options(test_walking_person_yield PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_walking_person_yield COMMAND test_walking_person_yield)

    add_executable(test_depth_camera_raycaster
        ../cpp/tests/test_depth_camera_raycaster.cpp
    )
    target_link_libraries(test_depth_camera_raycaster PRIVATE
        gazebo_sim_policy::gazebo_sim_policy
        GTest::gtest_main
    )
    target_compile_options(test_depth_camera_raycaster PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_depth_camera_raycaster COMMAND test_depth_camera_raycaster)

    add_executable(test_swept_lidar_noise_model
        ../cpp/tests/test_swept_lidar_noise_model.cpp
    )
    target_link_libraries(test_swept_lidar_noise_model PRIVATE
        gazebo_sim_policy::gazebo_sim_policy
        GTest::gtest_main
    )
    target_compile_options(test_swept_lidar_noise_model PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_swept_lidar_noise_model COMMAND test_swept_lidar_noise_model)

    add_executable(test_diff_drive_odom_noise_model
        ../cpp/tests/test_diff_drive_odom_noise_model.cpp
    )
    target_link_libraries(test_diff_drive_odom_noise_model PRIVATE
        gazebo_sim_policy::gazebo_sim_policy
        GTest::gtest_main
    )
    target_compile_options(test_diff_drive_odom_noise_model PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_diff_drive_odom_noise_model COMMAND test_diff_drive_odom_noise_model)

    add_executable(test_async_wheel_clock_model
        ../cpp/tests/test_async_wheel_clock_model.cpp
    )
    target_link_libraries(test_async_wheel_clock_model PRIVATE
        gazebo_sim_policy::gazebo_sim_policy
        GTest::gtest_main
    )
    target_compile_options(test_async_wheel_clock_model PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_async_wheel_clock_model COMMAND test_async_wheel_clock_model)

    add_executable(test_battery_and_hold_policy
        ../cpp/tests/test_battery_and_hold_policy.cpp
    )
    target_link_libraries(test_battery_and_hold_policy PRIVATE
        gazebo_sim_policy::gazebo_sim_policy
        GTest::gtest_main
    )
    target_compile_options(test_battery_and_hold_policy PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_battery_and_hold_policy COMMAND test_battery_and_hold_policy)

    add_executable(test_wheel_speed_torque_controller
        ../cpp/tests/test_wheel_speed_torque_controller.cpp
    )
    target_link_libraries(test_wheel_speed_torque_controller PRIVATE
        gazebo_sim_policy::gazebo_sim_policy
        GTest::gtest_main
    )
    target_compile_options(test_wheel_speed_torque_controller PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_wheel_speed_torque_controller COMMAND test_wheel_speed_torque_controller)

    add_executable(test_sim_rate_scaler
        ../cpp/tests/test_sim_rate_scaler.cpp
    )
    target_link_libraries(test_sim_rate_scaler PRIVATE
        gazebo_sim_policy::gazebo_sim_policy
        GTest::gtest_main
    )
    target_compile_options(test_sim_rate_scaler PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_sim_rate_scaler COMMAND test_sim_rate_scaler)

    add_executable(test_imu_noise_model
        ../cpp/tests/test_imu_noise_model.cpp
    )
    target_link_libraries(test_imu_noise_model PRIVATE
        gazebo_sim_policy::gazebo_sim_policy
        GTest::gtest_main
    )
    target_compile_options(test_imu_noise_model PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_imu_noise_model COMMAND test_imu_noise_model)

    add_executable(test_camera_lens_distortion
        ../cpp/tests/test_camera_lens_distortion.cpp
    )
    target_link_libraries(test_camera_lens_distortion PRIVATE
        gazebo_sim_policy::gazebo_sim_policy
        GTest::gtest_main
    )
    target_compile_options(test_camera_lens_distortion PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_camera_lens_distortion COMMAND test_camera_lens_distortion)

    add_executable(test_fisheye_camera_remap
        ../cpp/tests/test_fisheye_camera_remap.cpp
    )
    target_link_libraries(test_fisheye_camera_remap PRIVATE
        gazebo_sim_policy::gazebo_sim_policy
        GTest::gtest_main
    )
    target_compile_options(test_fisheye_camera_remap PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_fisheye_camera_remap COMMAND test_fisheye_camera_remap)

    add_executable(test_camera_ae_awb
        ../cpp/tests/test_camera_ae_awb.cpp
    )
    target_compile_definitions(test_camera_ae_awb PRIVATE
        CAMERA4_AE_AWB_YAML_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../models/trolley_cart/camera4_ae_awb.yaml"
    )
    target_link_libraries(test_camera_ae_awb PRIVATE
        gazebo_sim_policy::gazebo_sim_policy
        GTest::gtest_main
    )
    target_compile_options(test_camera_ae_awb PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_camera_ae_awb COMMAND test_camera_ae_awb)

    add_executable(test_arm_kinematics_and_encoder
        ../cpp/tests/test_arm_kinematics_and_encoder.cpp
    )
    target_link_libraries(test_arm_kinematics_and_encoder PRIVATE
        gazebo_sim_policy::gazebo_sim_policy
        GTest::gtest_main
    )
    target_compile_options(test_arm_kinematics_and_encoder PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_arm_kinematics_and_encoder COMMAND test_arm_kinematics_and_encoder)

    add_executable(test_tb3_arm_and_gripper
        ../cpp/tests/test_tb3_arm_and_gripper.cpp
    )
    target_link_libraries(test_tb3_arm_and_gripper PRIVATE
        gazebo_sim_policy::gazebo_sim_policy
        GTest::gtest_main
    )
    target_compile_options(test_tb3_arm_and_gripper PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_tb3_arm_and_gripper COMMAND test_tb3_arm_and_gripper)

    add_executable(test_ros2_diff_drive_adapter_policy
        ../cpp/tests/test_ros2_diff_drive_adapter_policy.cpp
    )
    target_link_libraries(test_ros2_diff_drive_adapter_policy PRIVATE
        gazebo_sim_policy::gazebo_sim_policy
        GTest::gtest_main
    )
    target_compile_options(test_ros2_diff_drive_adapter_policy PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_ros2_diff_drive_adapter_policy COMMAND test_ros2_diff_drive_adapter_policy)

    add_executable(test_ros2_camera_and_arm_policy
        ../cpp/tests/test_ros2_camera_and_arm_policy.cpp
    )
    target_link_libraries(test_ros2_camera_and_arm_policy PRIVATE
        gazebo_sim_policy::gazebo_sim_policy
        GTest::gtest_main
    )
    target_compile_options(test_ros2_camera_and_arm_policy PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_ros2_camera_and_arm_policy COMMAND test_ros2_camera_and_arm_policy)

    add_executable(test_stereo_depth_noise_model
        ../cpp/tests/test_stereo_depth_noise_model.cpp
    )
    target_link_libraries(test_stereo_depth_noise_model PRIVATE
        gazebo_sim_policy::gazebo_sim_policy
        GTest::gtest_main
    )
    target_compile_options(test_stereo_depth_noise_model PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_stereo_depth_noise_model COMMAND test_stereo_depth_noise_model)

    add_executable(test_primitive_raycaster_parity
        ../cpp/tests/test_primitive_raycaster_parity.cpp
    )
    target_link_libraries(test_primitive_raycaster_parity PRIVATE
        gazebo_sim_policy::gazebo_sim_policy
        GTest::gtest_main
    )
    target_compile_options(test_primitive_raycaster_parity PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_primitive_raycaster_parity COMMAND test_primitive_raycaster_parity)

    add_executable(test_contact_monitor
        ../cpp/tests/test_contact_monitor.cpp
    )
    target_link_libraries(test_contact_monitor PRIVATE
        gazebo_sim_policy::gazebo_sim_policy
        GTest::gtest_main
    )
    target_compile_options(test_contact_monitor PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_contact_monitor COMMAND test_contact_monitor)

    add_executable(test_hot_path_optimizations
        ../cpp/tests/test_hot_path_optimizations.cpp
    )
    target_link_libraries(test_hot_path_optimizations PRIVATE
        gazebo_sim_policy::gazebo_sim_policy
        GTest::gtest_main
    )
    target_compile_options(test_hot_path_optimizations PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_hot_path_optimizations COMMAND test_hot_path_optimizations)

    add_executable(test_lidar_surface_texture
        ../cpp/tests/test_lidar_surface_texture.cpp
    )
    target_link_libraries(test_lidar_surface_texture PRIVATE
        gazebo_sim_policy::gazebo_sim_policy
        GTest::gtest_main
    )
    target_compile_options(test_lidar_surface_texture PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_lidar_surface_texture COMMAND test_lidar_surface_texture)

    add_executable(test_perf_wave2
        ../cpp/tests/test_perf_wave2.cpp
    )
    target_link_libraries(test_perf_wave2 PRIVATE
        gazebo_sim_policy::gazebo_sim_policy
        GTest::gtest_main
    )
    target_compile_options(test_perf_wave2 PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_perf_wave2 COMMAND test_perf_wave2)

    add_executable(test_wheel_cmd_trace
        ../cpp/tests/test_wheel_cmd_trace.cpp
    )
    target_link_libraries(test_wheel_cmd_trace PRIVATE
        gazebo_sim_policy::gazebo_sim_policy
        GTest::gtest_main
    )
    target_compile_options(test_wheel_cmd_trace PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_wheel_cmd_trace COMMAND test_wheel_cmd_trace)

    add_executable(test_lidar_acquisition_timing
        ../cpp/tests/test_lidar_acquisition_timing.cpp
    )
    target_link_libraries(test_lidar_acquisition_timing PRIVATE
        gazebo_sim_policy::gazebo_sim_policy
        GTest::gtest_main
    )
    target_compile_options(test_lidar_acquisition_timing PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_lidar_acquisition_timing COMMAND test_lidar_acquisition_timing)

    add_executable(test_diff_drive_plugin_policy
        tests/test_diff_drive_plugin_policy.cpp
    )
    target_include_directories(test_diff_drive_plugin_policy PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/diff_drive_fidelity
        ${CMAKE_CURRENT_SOURCE_DIR}/swept_lidar
    )
    target_link_libraries(test_diff_drive_plugin_policy PRIVATE
        DiffDriveFidelityPlugin
        SweptLidarPlugin
        gazebo_sim_policy::gazebo_sim_policy
        gz-sim::gz-sim
        gz-msgs::gz-msgs
        gz-transport::gz-transport
        sdformat::sdformat
        GTest::gtest
    )
    target_compile_options(test_diff_drive_plugin_policy PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_diff_drive_plugin_policy COMMAND test_diff_drive_plugin_policy)

    add_executable(test_swept_lidar_cache
        tests/test_swept_lidar_cache.cpp
    )
    target_include_directories(test_swept_lidar_cache PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/swept_lidar
    )
    target_link_libraries(test_swept_lidar_cache PRIVATE
        SweptLidarPlugin
        gazebo_sim_policy::gazebo_sim_policy
        gz-sim::gz-sim
        gz-msgs::gz-msgs
        gz-transport::gz-transport
        sdformat::sdformat
        GTest::gtest_main
    )
    target_compile_options(test_swept_lidar_cache PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_swept_lidar_cache COMMAND test_swept_lidar_cache)

    add_executable(test_sensor_fidelity_upgrades
        tests/test_sensor_fidelity_upgrades.cpp
    )
    target_include_directories(test_sensor_fidelity_upgrades PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/swept_lidar
    )
    target_link_libraries(test_sensor_fidelity_upgrades PRIVATE
        SweptLidarPlugin
        gazebo_sim_policy::gazebo_sim_policy
        gz-sim::gz-sim
        gz-msgs::gz-msgs
        gz-transport::gz-transport
        sdformat::sdformat
        GTest::gtest_main
    )
    target_compile_options(test_sensor_fidelity_upgrades PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_sensor_fidelity_upgrades COMMAND test_sensor_fidelity_upgrades)

    add_executable(test_depth_camera_cache
        tests/test_depth_camera_cache.cpp
    )
    target_include_directories(test_depth_camera_cache PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/depth_camera
    )
    target_link_libraries(test_depth_camera_cache PRIVATE
        DepthCameraPlugin
        gazebo_sim_policy::gazebo_sim_policy
        gz-sim::gz-sim
        gz-msgs::gz-msgs
        gz-transport::gz-transport
        sdformat::sdformat
        GTest::gtest_main
    )
    target_compile_options(test_depth_camera_cache PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_depth_camera_cache COMMAND test_depth_camera_cache)

    add_executable(test_plugin_edge_fixes
        tests/test_plugin_edge_fixes.cpp
    )
    target_include_directories(test_plugin_edge_fixes PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/fisheye_camera
        ${CMAKE_CURRENT_SOURCE_DIR}/gazebo_arm
        ${CMAKE_CURRENT_SOURCE_DIR}/gazebo_gripper
        ${CMAKE_CURRENT_SOURCE_DIR}/orgo_lift
    )
    target_link_libraries(test_plugin_edge_fixes PRIVATE
        Gzs1ArmPlugin
        Gzs1GripperPlugin
        FisheyeCameraPlugin
        gazebo_sim_policy::gazebo_sim_policy
        gz-sim::gz-sim
        gz-msgs::gz-msgs
        gz-transport::gz-transport
        sdformat::sdformat
        GTest::gtest
    )
    target_compile_options(test_plugin_edge_fixes PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_plugin_edge_fixes COMMAND test_plugin_edge_fixes)

    add_executable(test_caster_cant_torque
        tests/test_caster_cant_torque.cpp
    )
    target_link_libraries(test_caster_cant_torque PRIVATE
        gazebo_sim_policy::gazebo_sim_policy
        GTest::gtest_main
    )
    target_compile_options(test_caster_cant_torque PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_caster_cant_torque COMMAND test_caster_cant_torque)

    add_executable(test_sim_run_health
        tests/test_sim_run_health.cpp
    )
    target_link_libraries(test_sim_run_health PRIVATE
        gazebo_sim_policy::gazebo_sim_policy
        GTest::gtest_main
    )
    target_compile_options(test_sim_run_health PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_sim_run_health COMMAND test_sim_run_health)

    add_executable(test_short_echo_model
        tests/test_short_echo_model.cpp
    )
    target_link_libraries(test_short_echo_model PRIVATE
        gazebo_sim_policy::gazebo_sim_policy
        GTest::gtest_main
    )
    target_compile_options(test_short_echo_model PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_short_echo_model COMMAND test_short_echo_model)

    add_executable(test_tim571_phasor_edge_model
        tests/test_tim571_phasor_edge_model.cpp
    )
    target_link_libraries(test_tim571_phasor_edge_model PRIVATE
        gazebo_sim_policy::gazebo_sim_policy
        GTest::gtest_main
    )
    target_compile_options(test_tim571_phasor_edge_model PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_tim571_phasor_edge_model COMMAND test_tim571_phasor_edge_model)

    add_executable(test_glass_specular_model
        tests/test_glass_specular_model.cpp
    )
    target_include_directories(test_glass_specular_model PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/swept_lidar
    )
    target_link_libraries(test_glass_specular_model PRIVATE
        SweptLidarPlugin
        gazebo_sim_policy::gazebo_sim_policy
        gz-sim::gz-sim
        gz-msgs::gz-msgs
        gz-transport::gz-transport
        sdformat::sdformat
        GTest::gtest_main
    )
    target_compile_options(test_glass_specular_model PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_glass_specular_model COMMAND test_glass_specular_model)

    add_executable(test_body_disturbance_policy
        ../cpp/tests/test_body_disturbance_policy.cpp
    )
    target_link_libraries(test_body_disturbance_policy PRIVATE
        gazebo_sim_policy::gazebo_sim_policy
    )
    target_compile_options(test_body_disturbance_policy PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_body_disturbance_policy COMMAND test_body_disturbance_policy)

    add_executable(test_camera_delivery_policy
        ../cpp/tests/test_camera_delivery_policy.cpp
    )
    target_link_libraries(test_camera_delivery_policy PRIVATE
        gazebo_sim_policy::gazebo_sim_policy
    )
    target_compile_options(test_camera_delivery_policy PRIVATE -Wall -Wextra -Werror=switch)
    add_test(NAME test_camera_delivery_policy COMMAND test_camera_delivery_policy)

    add_executable(gazebo_stop_bound_oracle
        ../cpp/tests/gazebo_stop_bound_oracle.cpp
    )
    target_link_libraries(gazebo_stop_bound_oracle PRIVATE
        gazebo_sim_policy::gazebo_sim_policy
    )
    target_compile_options(gazebo_stop_bound_oracle PRIVATE -Wall -Wextra -Werror=switch)
endif()
