cmake_minimum_required(VERSION 3.16)
project(vacuum_gripper LANGUAGES CXX)

find_package(ignition-gazebo6 REQUIRED)

add_library(vacuum_gripper SHARED vacuum_gripper.cpp)
target_compile_features(vacuum_gripper PRIVATE cxx_std_17)
target_link_libraries(vacuum_gripper PRIVATE ignition-gazebo6::ignition-gazebo6)
