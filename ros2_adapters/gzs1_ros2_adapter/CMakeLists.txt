cmake_minimum_required(VERSION 3.21)
project(gzs1_ros2_adapter LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(ZMQ REQUIRED IMPORTED_TARGET libzmq)

set(GAZEBO_SIM_MODULE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../..")
set(GZS1_MESSAGES_CPP "${GAZEBO_SIM_MODULE_ROOT}/cpp/src/GazeboSimLinkMessages.cpp")
if(NOT EXISTS "${GZS1_MESSAGES_CPP}")
    message(FATAL_ERROR "Missing GZS1 codec source: ${GZS1_MESSAGES_CPP}")
endif()

add_library(gzs1_wire_codec STATIC
    "${GZS1_MESSAGES_CPP}"
)
target_include_directories(gzs1_wire_codec PUBLIC
    "${GAZEBO_SIM_MODULE_ROOT}/cpp/include"
    "${GAZEBO_SIM_MODULE_ROOT}/policy/include"
)
target_compile_options(gzs1_wire_codec PRIVATE -Wall -Wextra -Werror=switch)

add_executable(gzs1_ros2_adapter_node
    src/gzs1_ros2_adapter_node.cpp
)
target_link_libraries(gzs1_ros2_adapter_node PRIVATE
    gzs1_wire_codec
    PkgConfig::ZMQ
    rclcpp::rclcpp
    ${rosgraph_msgs_TARGETS}
    ${sensor_msgs_TARGETS}
    ${geometry_msgs_TARGETS}
    ${nav_msgs_TARGETS}
    ${tf2_msgs_TARGETS}
    ${trajectory_msgs_TARGETS}
    ${std_srvs_TARGETS}
)
target_compile_options(gzs1_ros2_adapter_node PRIVATE -Wall -Wextra -Werror=switch)

install(TARGETS gzs1_ros2_adapter_node
    DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch
    DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(test_gzs1_ros2_adapter_helpers
        test/test_gzs1_ros2_adapter_helpers.cpp
    )
    target_include_directories(test_gzs1_ros2_adapter_helpers PRIVATE src)
    target_link_libraries(test_gzs1_ros2_adapter_helpers
        gzs1_wire_codec
        PkgConfig::ZMQ
        ${sensor_msgs_TARGETS}
    )
    target_compile_options(test_gzs1_ros2_adapter_helpers PRIVATE -Wall -Wextra -Werror=switch)
endif()

ament_package()
