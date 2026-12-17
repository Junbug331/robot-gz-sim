# Standalone top-level CMake entry for the Gazebo simulator module (robot-gz-sim).
# Builds the ROS-free wire policy and C++17 ZeroMQ client libraries directly, and when
# GAZEBO_SIM_BUILD_SIMULATOR=ON delegates the Gazebo Jetty plugins and ROS 2 Lyrical bridge
# build to scripts/build_simulator.sh in an isolated child process.

cmake_minimum_required(VERSION 3.21)
project(gazebo_sim VERSION 1.0.0 LANGUAGES CXX)

option(GAZEBO_SIM_BUILD_TESTS "Build gazebo_sim standalone tests" ON)
option(GAZEBO_SIM_BUILD_EXAMPLES "Build standalone gazebo_sim sample consumers" OFF)
option(GAZEBO_SIM_BUILD_SIMULATOR
    "Build Gazebo Jetty plugins and ROS 2 Lyrical bridge via scripts/build_simulator.sh" OFF)
set(GAZEBO_SIM_ROS_SETUP "/opt/ros/lyrical/setup.bash" CACHE FILEPATH
    "Path to ROS 2 Lyrical setup script sourced inside scripts/build_simulator.sh")

if(PROJECT_IS_TOP_LEVEL)
    enable_testing()
endif()

# Every test registered in this directory tree carries the label `gazebo`: ctest -L gazebo.
set_directory_properties(PROPERTIES LABELS gazebo)

if(NOT TARGET gazebo_sim_policy)
    add_subdirectory(policy)
endif()
if(NOT TARGET gazebo_sim_link_client)
    add_subdirectory(cpp)
endif()
if(GAZEBO_SIM_BUILD_EXAMPLES)
    add_subdirectory(examples/cpp_gzs1_driver)
endif()

if(GAZEBO_SIM_BUILD_TESTS)
    find_package(Python3 REQUIRED COMPONENTS Interpreter)
    add_test(NAME gazebo_sim_worker_follow_world_test
        COMMAND ${Python3_EXECUTABLE} -B "${CMAKE_CURRENT_SOURCE_DIR}/scripts/tests/test_worker_follow_world.py"
    )
    set_tests_properties(gazebo_sim_worker_follow_world_test PROPERTIES TIMEOUT 30)
    add_test(NAME gazebo_sim_dynamic_warehouse_test
        COMMAND ${Python3_EXECUTABLE} -B "${CMAKE_CURRENT_SOURCE_DIR}/scripts/tests/test_dynamic_warehouse.py"
    )
    set_tests_properties(gazebo_sim_dynamic_warehouse_test PROPERTIES TIMEOUT 30)
    add_test(NAME gazebo_sim_generate_world_map_test
        COMMAND ${Python3_EXECUTABLE} -B "${CMAKE_CURRENT_SOURCE_DIR}/scripts/tests/test_generate_world_map.py"
    )
    set_tests_properties(gazebo_sim_generate_world_map_test PROPERTIES TIMEOUT 30)
    add_test(NAME gazebo_sim_cp_on_cell_worlds_test
        COMMAND ${Python3_EXECUTABLE} -B "${CMAKE_CURRENT_SOURCE_DIR}/scripts/tests/test_cp_on_cell_worlds.py"
    )
    set_tests_properties(gazebo_sim_cp_on_cell_worlds_test PROPERTIES TIMEOUT 30)
    add_test(NAME gazebo_sim_rolltainer_real_rack_scenes_test
        COMMAND ${Python3_EXECUTABLE} -B "${CMAKE_CURRENT_SOURCE_DIR}/scripts/tests/test_rolltainer_real_rack_scenes.py"
    )
    set_tests_properties(gazebo_sim_rolltainer_real_rack_scenes_test PROPERTIES TIMEOUT 30)
    add_test(NAME gazebo_sim_rolltainer_caster_swivel_contract_test
        COMMAND ${Python3_EXECUTABLE} -B "${CMAKE_CURRENT_SOURCE_DIR}/scripts/tests/test_rolltainer_caster_swivel_contract.py"
    )
    set_tests_properties(gazebo_sim_rolltainer_caster_swivel_contract_test PROPERTIES TIMEOUT 30)
    add_test(NAME gazebo_sim_robot_caster_swivel_contract_test
        COMMAND ${Python3_EXECUTABLE} -B "${CMAKE_CURRENT_SOURCE_DIR}/scripts/tests/test_robot_caster_swivel_contract.py"
    )
    set_tests_properties(gazebo_sim_robot_caster_swivel_contract_test PROPERTIES TIMEOUT 30)
    add_test(NAME gazebo_sim_caster_reversal_physics_contract_test
        COMMAND ${Python3_EXECUTABLE} -B "${CMAKE_CURRENT_SOURCE_DIR}/scripts/tests/test_caster_reversal_physics_contract.py"
    )
    set_tests_properties(gazebo_sim_caster_reversal_physics_contract_test PROPERTIES TIMEOUT 30)
    add_test(NAME gazebo_sim_trolley_turn_response_contract_test
        COMMAND ${Python3_EXECUTABLE} -B "${CMAKE_CURRENT_SOURCE_DIR}/scripts/tests/test_trolley_turn_response_contract.py"
    )
    set_tests_properties(gazebo_sim_trolley_turn_response_contract_test PROPERTIES TIMEOUT 30)
    add_test(NAME gazebo_sim_robot_odom_drift_xacro_test
        COMMAND ${Python3_EXECUTABLE} -B "${CMAKE_CURRENT_SOURCE_DIR}/scripts/tests/test_robot_odom_drift_xacro.py"
    )
    set_tests_properties(gazebo_sim_robot_odom_drift_xacro_test PROPERTIES TIMEOUT 30)
    add_test(NAME gazebo_sim_robot_imu_defaults_test
        COMMAND ${Python3_EXECUTABLE} -B "${CMAKE_CURRENT_SOURCE_DIR}/scripts/tests/test_robot_imu_defaults.py"
    )
    set_tests_properties(gazebo_sim_robot_imu_defaults_test PROPERTIES TIMEOUT 30)
    add_test(NAME gazebo_sim_ros2_portability_contract_test
        COMMAND ${Python3_EXECUTABLE} -B "${CMAKE_CURRENT_SOURCE_DIR}/scripts/tests/test_ros2_portability_contract.py"
    )
    set_tests_properties(gazebo_sim_ros2_portability_contract_test PROPERTIES TIMEOUT 30)
    add_test(NAME gazebo_sim_launch_sensor_params_test
        COMMAND ${Python3_EXECUTABLE} -B "${CMAKE_CURRENT_SOURCE_DIR}/scripts/tests/test_launch_sensor_params.py"
    )
    set_tests_properties(gazebo_sim_launch_sensor_params_test PROPERTIES TIMEOUT 30)
    add_test(NAME gazebo_sim_ros2_examples_contract_test
        COMMAND ${Python3_EXECUTABLE} -B "${CMAKE_CURRENT_SOURCE_DIR}/scripts/tests/test_ros2_examples_contract.py"
    )
    set_tests_properties(gazebo_sim_ros2_examples_contract_test PROPERTIES TIMEOUT 30)
    add_test(NAME gazebo_sim_fleet_suite_test
        COMMAND ${Python3_EXECUTABLE} -B "${CMAKE_CURRENT_SOURCE_DIR}/scripts/tests/test_fleet_suite.py"
    )
    set_tests_properties(gazebo_sim_fleet_suite_test PROPERTIES TIMEOUT 30)
    add_test(NAME gazebo_sim_lifter_relay_test
        COMMAND ${Python3_EXECUTABLE} -B "${CMAKE_CURRENT_SOURCE_DIR}/scripts/tests/test_lifter_relay.py"
    )
    set_tests_properties(gazebo_sim_lifter_relay_test PROPERTIES TIMEOUT 120)
    add_test(NAME gazebo_sim_gz_rolltainer_gate_test
        COMMAND ${Python3_EXECUTABLE} -B "${CMAKE_CURRENT_SOURCE_DIR}/scripts/tests/test_gz_rolltainer_gate.py"
    )
    set_tests_properties(gazebo_sim_gz_rolltainer_gate_test PROPERTIES TIMEOUT 60)
    add_test(NAME gazebo_sim_launcher_adapter_discovery_test
        COMMAND ${Python3_EXECUTABLE} -B "${CMAKE_CURRENT_SOURCE_DIR}/scripts/tests/test_sim_launcher_adapter_discovery.py"
    )
    set_tests_properties(gazebo_sim_launcher_adapter_discovery_test PROPERTIES TIMEOUT 120)
    add_test(NAME gazebo_sim_transport_timing_failures_test
        COMMAND ${Python3_EXECUTABLE} -B "${CMAKE_CURRENT_SOURCE_DIR}/scripts/tests/test_transport_timing_and_failures.py"
    )
    set_tests_properties(gazebo_sim_transport_timing_failures_test PROPERTIES TIMEOUT 30)
    add_test(NAME gazebo_sim_joystick_passthrough_test
        COMMAND ${Python3_EXECUTABLE} -B "${CMAKE_CURRENT_SOURCE_DIR}/scripts/tests/test_joystick_passthrough.py"
    )
    set_tests_properties(gazebo_sim_joystick_passthrough_test PROPERTIES TIMEOUT 30)
    add_test(NAME gazebo_sim_user_scripts_core_test
        COMMAND ${Python3_EXECUTABLE} -B "${CMAKE_CURRENT_SOURCE_DIR}/scripts/tests/test_user_scripts_core.py"
    )
    set_tests_properties(gazebo_sim_user_scripts_core_test PROPERTIES TIMEOUT 60)
    foreach(adapter_test_stem IN ITEMS realsense_d455_and_wt901 six_robots_suite rolltainer_maps user_scripts_adapter)
        file(GLOB adapter_test_scripts "${CMAKE_CURRENT_SOURCE_DIR}/adapters/*/tests/test_${adapter_test_stem}.py")
        foreach(adapter_test_script IN LISTS adapter_test_scripts)
            add_test(NAME gazebo_sim_${adapter_test_stem}_test
                COMMAND ${Python3_EXECUTABLE} -B "${adapter_test_script}"
            )
            if(adapter_test_stem STREQUAL "user_scripts_adapter")
                set_tests_properties(gazebo_sim_${adapter_test_stem}_test PROPERTIES TIMEOUT 90)
            else()
                set_tests_properties(gazebo_sim_${adapter_test_stem}_test PROPERTIES TIMEOUT 30)
            endif()
            break()
        endforeach()
    endforeach()
    if(PROJECT_IS_TOP_LEVEL AND TARGET gazebo_stop_bound_oracle)
        add_test(NAME gazebo_sim_stop_bound_test
            COMMAND ${Python3_EXECUTABLE} -B "${CMAKE_CURRENT_SOURCE_DIR}/scripts/tests/test_stop_bound.py"
                --cpp-oracle $<TARGET_FILE:gazebo_stop_bound_oracle>
        )
        set_tests_properties(gazebo_sim_stop_bound_test PROPERTIES TIMEOUT 30)
    endif()
endif()

if(GAZEBO_SIM_BUILD_SIMULATOR)
    if(NOT EXISTS "${GAZEBO_SIM_ROS_SETUP}")
        message(FATAL_ERROR
            "GAZEBO_SIM_BUILD_SIMULATOR=ON requires ROS 2 Lyrical + Gazebo Jetty "
            "(${GAZEBO_SIM_ROS_SETUP} not found). Configure inside a ROS 2 Lyrical + Gazebo Jetty "
            "environment or docker/Dockerfile, "
            "or pass -DGAZEBO_SIM_BUILD_SIMULATOR=OFF for a ROS-free C++ SDK build.")
    endif()
    set(_gazebo_sim_build_type "${CMAKE_BUILD_TYPE}")
    if(NOT _gazebo_sim_build_type)
        set(_gazebo_sim_build_type "Release")
    endif()
    add_custom_target(gazebo_sim_simulator ALL
        COMMAND /bin/bash "${CMAKE_CURRENT_SOURCE_DIR}/scripts/build_simulator.sh"
            --source-dir "${CMAKE_CURRENT_SOURCE_DIR}"
            --build-root "${CMAKE_CURRENT_BINARY_DIR}/simulator_build"
            --install-root "${CMAKE_CURRENT_BINARY_DIR}/simulator_install"
            --ros-setup "${GAZEBO_SIM_ROS_SETUP}"
            --build-type "${_gazebo_sim_build_type}"
        COMMENT "Building robot-gz-sim plugins and ROS 2 bridge"
        VERBATIM
    )
endif()
