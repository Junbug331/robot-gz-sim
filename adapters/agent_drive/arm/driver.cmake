# Optional Gazebo Harmonic manipulator driver ("gazebo"), registered ONLY when BUILD_ROS_GAZEBO_SIM=ON.
rm_add_driver(
    ID      gazebo
    CLASS   GazeboManipulator
    HEADER  gazebo_sim/arm/GazeboManipulator.h
)

add_library(manipulator_driver_gazebo STATIC ${CMAKE_CURRENT_LIST_DIR}/GazeboManipulator.cpp)
target_include_directories(manipulator_driver_gazebo
    PUBLIC  ${CMAKE_CURRENT_LIST_DIR}/include
    PRIVATE ${CMAKE_SOURCE_DIR}/sim/robot-gz-sim/cpp/include
)
target_link_libraries(manipulator_driver_gazebo
    PUBLIC  manipulator_core manipulator_descriptions
    PRIVATE gazebo_sim_link_client number_parse thread_signal_stack spdlog::spdlog
)
target_compile_options(manipulator_driver_gazebo PRIVATE ${RM_WARNINGS})
target_link_libraries(manipulator_drivers PUBLIC manipulator_driver_gazebo)
target_link_libraries(robot_manipulator INTERFACE manipulator_driver_gazebo)
list(APPEND RM_DRIVER_TARGETS manipulator_driver_gazebo)
