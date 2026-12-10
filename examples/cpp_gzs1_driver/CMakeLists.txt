cmake_minimum_required(VERSION 3.21)
project(gazebo_sim_cpp_gzs1_driver LANGUAGES CXX)

add_executable(gzs1_sample_driver
    gzs1_sample_driver.cpp
)
target_compile_features(gzs1_sample_driver PRIVATE cxx_std_17)
target_link_libraries(gzs1_sample_driver PRIVATE gazebo_sim_link_client)
target_compile_options(gzs1_sample_driver PRIVATE -Wall -Wextra -Werror=switch)
