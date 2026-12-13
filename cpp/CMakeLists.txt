cmake_minimum_required(VERSION 3.22)
project(wip_check LANGUAGES CXX)

find_package(pinocchio REQUIRED)

add_executable(wip_check wip_check.cpp)
target_compile_features(wip_check PRIVATE cxx_std_17)
target_link_libraries(wip_check PRIVATE pinocchio::pinocchio)
