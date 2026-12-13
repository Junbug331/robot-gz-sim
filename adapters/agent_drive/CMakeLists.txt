# sim/robot-gz-sim/adapters/agent_drive: ROS-free agent_drive side of the optional Gazebo simulator (DESIGN.md, PROTOCOL.md).
# Read only when BUILD_ROS_GAZEBO_SIM=ON; mutually exclusive with BUILD_SIM_ONLY.

# Every test registered in this directory tree carries the label `gazebo`: ctest -L gazebo.
set_directory_properties(PROPERTIES LABELS gazebo)

if(BUILD_SIM_ONLY)
    message(FATAL_ERROR "BUILD_ROS_GAZEBO_SIM runs agent_drive in hardware mode, which BUILD_SIM_ONLY refuses")
endif()

find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBZMQ REQUIRED IMPORTED_TARGET libzmq)
find_package(yaml-cpp REQUIRED)
if(TARGET yaml-cpp::yaml-cpp)
    set(GAZEBO_SIM_YAML_CPP yaml-cpp::yaml-cpp)
else()
    set(GAZEBO_SIM_YAML_CPP yaml-cpp)
endif()

# ROS-free wire codec library (plain C++17 + libzmq, no ROS or Gazebo dependencies).
if(NOT TARGET gazebo_sim_link_client)
    add_subdirectory(${CMAKE_SOURCE_DIR}/sim/robot-gz-sim/cpp ${CMAKE_BINARY_DIR}/gazebo_sim_cpp)
endif()

add_library(gazebo_sim_link STATIC
    src/GazeboSimLinkReceiver.cpp
)
target_include_directories(gazebo_sim_link PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(gazebo_sim_link PUBLIC gazebo_sim_link_client)
target_link_libraries(gazebo_sim_link PRIVATE thread_signal_stack)

# Optional LiDAR type "gazebo" (generic rig or explicit INTENDED FIDELITY.md row only).
add_library(gazebo_sim_lidar STATIC
    src/GazeboLidarDriver.cpp
)
target_link_libraries(gazebo_sim_lidar PUBLIC gazebo_sim_link lidar_abstract)
target_link_libraries(gazebo_sim_lidar PRIVATE spdlog::spdlog)
target_link_libraries(lidar_factory PRIVATE gazebo_sim_lidar)

# Optional IMU vendor "gazebo" (generic rig or explicit INTENDED FIDELITY.md row only).
target_sources(imu_driver PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src/GazeboImuSource.cpp)
target_link_libraries(imu_driver PRIVATE gazebo_sim_link)

# Optional wheel stack selected by motor.yaml gazebo: block (generic rig or explicit INTENDED FIDELITY.md row only).
add_library(gazebo_sim_motor STATIC
    src/GazeboDriveLaw.cpp
    src/GazeboWheelLink.cpp
    src/GazeboActuator.cpp
    src/GazeboMotorStack.cpp
)
target_include_directories(gazebo_sim_motor PRIVATE ${CMAKE_SOURCE_DIR}/sim/robot-gz-sim/policy/include)
target_link_libraries(gazebo_sim_motor PUBLIC gazebo_sim_link motor_factory ${GAZEBO_SIM_YAML_CPP})
target_link_libraries(gazebo_sim_motor PRIVATE yaml_read zlac_drive moons_actuator leadshine_actuator vesc_drive vesc_actuator spdlog::spdlog)
target_link_libraries(motor_backend PRIVATE gazebo_sim_motor)

# Camera source "gazebo" (camera_source in the robot profile): the simulator's camera streams, depth SDK cameras, and controls.
if(TARGET camera_sources)
    find_package(OpenCV REQUIRED COMPONENTS core)
    if(NOT TARGET Eigen3::Eigen)
        find_package(Eigen3 REQUIRED)
    endif()
    add_library(gazebo_sim_camera STATIC
        src/GazeboCamera.cpp
        src/GazeboDepthSdkCamera.cpp
    )
    target_include_directories(gazebo_sim_camera PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${CMAKE_SOURCE_DIR}/app
    )
    target_link_libraries(gazebo_sim_camera PUBLIC gazebo_sim_link camera_controls opencv_core Eigen3::Eigen)
    target_link_libraries(gazebo_sim_camera PRIVATE spdlog::spdlog thread_signal_stack)
    target_link_libraries(camera_sources PRIVATE gazebo_sim_camera)
else()
    message(STATUS "Skipping gazebo_sim_camera: target 'camera_sources' is not defined in this agent_drive tree (camera_source: gazebo hook not present)")
endif()

# Primary real-transport bridge for serial devices: GZS1 -> PTY speaking real STL-27L and WT901 wire protocols.
add_library(gazebo_serial_emu STATIC
    src/GazeboStl27lWireEncoder.cpp
    src/GazeboWt901WireEncoder.cpp
    src/GazeboSerialPtyEndpoint.cpp
    src/GazeboSerialDeviceBridge.cpp
)
target_link_libraries(gazebo_serial_emu PUBLIC gazebo_sim_link)
target_link_libraries(gazebo_serial_emu PRIVATE stl27l_lib spdlog::spdlog)

add_executable(gazebo_serial_bridge src/gazebo_serial_bridge_main.cpp)
target_link_libraries(gazebo_serial_bridge PRIVATE gazebo_serial_emu spdlog::spdlog)
agent_drive_tool_program(gazebo_serial_bridge)

if(BUILD_TESTS)
    add_subdirectory(tests)
endif()
