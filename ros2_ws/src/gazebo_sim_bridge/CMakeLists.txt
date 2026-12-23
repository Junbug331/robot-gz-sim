cmake_minimum_required(VERSION 3.21)
project(gazebo_sim_bridge LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(gazebo_sim_policy REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(gz_transport_vendor QUIET)
find_package(gz_msgs_vendor QUIET)
find_package(gz-transport REQUIRED)
find_package(gz-msgs REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(ZMQ REQUIRED IMPORTED_TARGET libzmq)
find_package(JPEG QUIET)

rosidl_generate_interfaces(${PROJECT_NAME}
    "srv/InjectFault.srv"
)

add_library(gzs1_codec STATIC
    src/Gzs1Codec.cpp
)
target_include_directories(gzs1_codec PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(gzs1_codec PUBLIC
    gazebo_sim_policy::gazebo_sim_policy
)
if(JPEG_FOUND)
    target_compile_definitions(gzs1_codec PUBLIC GAZEBO_SIM_HAVE_LIBJPEG=1)
    target_link_libraries(gzs1_codec PUBLIC JPEG::JPEG)
endif()
target_compile_options(gzs1_codec PRIVATE -Wall -Wextra -Werror=switch)

add_library(imu_noise_delay_lib STATIC
    src/ImuNoiseDelayNode.cpp
)
target_include_directories(imu_noise_delay_lib PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(imu_noise_delay_lib PUBLIC
    gazebo_sim_policy::gazebo_sim_policy
    gz-transport::gz-transport
    gz-msgs::gz-msgs
    rclcpp::rclcpp
    ${nav_msgs_TARGETS}
    ${sensor_msgs_TARGETS}
    ${std_msgs_TARGETS}
)
target_compile_options(imu_noise_delay_lib PRIVATE -Wall -Wextra -Werror=switch)

add_executable(imu_noise_delay_node
    src/imu_noise_delay_main.cpp
)
target_link_libraries(imu_noise_delay_node PRIVATE
    imu_noise_delay_lib
)
target_compile_options(imu_noise_delay_node PRIVATE -Wall -Wextra -Werror=switch)

add_executable(gazebo_sim_link_bridge_node
    src/GazeboSimLinkBridge.cpp
    src/SensorRelay.cpp
    src/ActuatorRelay.cpp
    src/CameraRelay.cpp
    src/DepthRelay.cpp
    src/FaultRelay.cpp
    src/gazebo_sim_link_bridge_main.cpp
)
target_include_directories(gazebo_sim_link_bridge_node PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(gazebo_sim_link_bridge_node PRIVATE
    gzs1_codec
    imu_noise_delay_lib
    PkgConfig::ZMQ
    gz-transport::gz-transport
    gz-msgs::gz-msgs
    rclcpp::rclcpp
    ${sensor_msgs_TARGETS}
    ${std_msgs_TARGETS}
    "${cpp_typesupport_target}"
)
target_compile_options(gazebo_sim_link_bridge_node PRIVATE -Wall -Wextra -Werror=switch)

add_executable(ros2_standard_adapter_node
    src/Ros2StandardAdapterNode.cpp
    src/ros2_standard_adapter_main.cpp
)
target_include_directories(ros2_standard_adapter_node PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(ros2_standard_adapter_node PRIVATE
    gazebo_sim_policy::gazebo_sim_policy
    gz-transport::gz-transport
    gz-msgs::gz-msgs
    rclcpp::rclcpp
    ${sensor_msgs_TARGETS}
    ${geometry_msgs_TARGETS}
    ${nav_msgs_TARGETS}
    ${tf2_msgs_TARGETS}
    ${trajectory_msgs_TARGETS}
)
target_compile_options(ros2_standard_adapter_node PRIVATE -Wall -Wextra -Werror=switch)

add_executable(d455_depth_processor_node
    src/D455DepthProcessorNode.cpp
    src/d455_depth_processor_main.cpp
)
target_include_directories(d455_depth_processor_node PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(d455_depth_processor_node PRIVATE
    gazebo_sim_policy::gazebo_sim_policy
    rclcpp::rclcpp
    ${sensor_msgs_TARGETS}
)
target_compile_options(d455_depth_processor_node PRIVATE -Wall -Wextra -Werror=switch)

install(TARGETS
    imu_noise_delay_node
    gazebo_sim_link_bridge_node
    ros2_standard_adapter_node
    d455_depth_processor_node
    DESTINATION lib/${PROJECT_NAME}
)
install(CODE "
    execute_process(COMMAND \${CMAKE_COMMAND} -E create_symlink
        d455_depth_processor_node
        \"\$ENV{DESTDIR}\${CMAKE_INSTALL_PREFIX}/lib/${PROJECT_NAME}/stereo_depth_processor_node\")
")
install(DIRECTORY config launch scripts
    DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(test_gzs1_golden_parity
        test/test_gzs1_golden_parity.cpp
    )
    if(NOT TARGET test_gzs1_golden_parity)
        message(FATAL_ERROR "ament_add_gtest failed to register test_gzs1_golden_parity")
    endif()
    target_link_libraries(test_gzs1_golden_parity gzs1_codec)
    target_compile_options(test_gzs1_golden_parity PRIVATE -Wall -Wextra -Werror=switch)

    ament_add_gtest(test_gzs1_camera_codec
        test/test_gzs1_camera_codec.cpp
    )
    if(NOT TARGET test_gzs1_camera_codec)
        message(FATAL_ERROR "ament_add_gtest failed to register test_gzs1_camera_codec")
    endif()
    target_link_libraries(test_gzs1_camera_codec gzs1_codec)
    target_compile_options(test_gzs1_camera_codec PRIVATE -Wall -Wextra -Werror=switch)

    ament_add_gtest(test_transport_and_timing
        test/test_transport_and_timing.cpp
        src/ImuNoiseDelayNode.cpp
        src/D455DepthProcessorNode.cpp
        src/Ros2StandardAdapterNode.cpp
        src/GazeboSimLinkBridge.cpp
        src/SensorRelay.cpp
        src/ActuatorRelay.cpp
        src/CameraRelay.cpp
        src/DepthRelay.cpp
        src/FaultRelay.cpp
    )
    if(NOT TARGET test_transport_and_timing)
        message(FATAL_ERROR "ament_add_gtest failed to register test_transport_and_timing")
    endif()
    target_include_directories(test_transport_and_timing PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
    )
    target_link_libraries(test_transport_and_timing
        gzs1_codec
        gazebo_sim_policy::gazebo_sim_policy
        PkgConfig::ZMQ
        gz-transport::gz-transport
        gz-msgs::gz-msgs
        rclcpp::rclcpp
        ${geometry_msgs_TARGETS}
        ${nav_msgs_TARGETS}
        ${sensor_msgs_TARGETS}
        ${std_msgs_TARGETS}
        ${tf2_msgs_TARGETS}
        ${trajectory_msgs_TARGETS}
        "${cpp_typesupport_target}"
    )
    target_compile_options(test_transport_and_timing PRIVATE -Wall -Wextra -Werror=switch)

    ament_add_gtest(test_gzs1_gripper_bridge
        test/test_gzs1_gripper_bridge.cpp
        src/GazeboSimLinkBridge.cpp
        src/SensorRelay.cpp
        src/ActuatorRelay.cpp
        src/CameraRelay.cpp
        src/DepthRelay.cpp
        src/FaultRelay.cpp
    )
    if(NOT TARGET test_gzs1_gripper_bridge)
        message(FATAL_ERROR "ament_add_gtest failed to register test_gzs1_gripper_bridge")
    endif()
    target_include_directories(test_gzs1_gripper_bridge PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
    )
    target_link_libraries(test_gzs1_gripper_bridge
        gzs1_codec
        gazebo_sim_policy::gazebo_sim_policy
        PkgConfig::ZMQ
        gz-transport::gz-transport
        gz-msgs::gz-msgs
        rclcpp::rclcpp
        ${sensor_msgs_TARGETS}
        ${std_msgs_TARGETS}
        "${cpp_typesupport_target}"
    )
    target_compile_options(test_gzs1_gripper_bridge PRIVATE -Wall -Wextra -Werror=switch)
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
