cmake_minimum_required(VERSION 3.16)
project(gazebo_sim_policy LANGUAGES CXX)

add_library(gazebo_sim_policy INTERFACE)
add_library(gazebo_sim_policy::gazebo_sim_policy ALIAS gazebo_sim_policy)
target_include_directories(gazebo_sim_policy INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

install(TARGETS gazebo_sim_policy EXPORT gazebo_sim_policyTargets)
install(DIRECTORY include/ DESTINATION include)
install(EXPORT gazebo_sim_policyTargets
    NAMESPACE gazebo_sim_policy::
    FILE gazebo_sim_policyConfig.cmake
    DESTINATION lib/cmake/gazebo_sim_policy
)
