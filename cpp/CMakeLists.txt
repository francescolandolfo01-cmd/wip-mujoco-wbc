cmake_minimum_required(VERSION 3.22)
project(wip_check LANGUAGES CXX)

find_package(pinocchio REQUIRED)

add_executable(wip_check wip_check.cpp)
target_compile_features(wip_check PRIVATE cxx_std_17)
target_link_libraries(wip_check PRIVATE pinocchio::pinocchio)

set(MUJOCO_DIR "$ENV{HOME}/opt/mujoco-4.2.0")
find_library(MUJOCO_LIB mujoco PATHS ${MUJOCO_DIR}/lib NO_DEFAULT_PATH REQUIRED)

add_executable(mj_fall mj_fall.cpp)
target_compile_features(mj_fall PRIVATE cxx_std_17)
target_include_directories(mj_fall PRIVATE ${MUJOCO_DIR}/include)
target_link_libraries(mj_fall PRIVATE ${MUJOCO_LIB})
target_compile_definitions(mj_fall PRIVATE MODEL_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../models/wip_planar.xml")
