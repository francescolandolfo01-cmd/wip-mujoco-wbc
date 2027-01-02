cmake_minimum_required(VERSION 3.8)
project(wip_mujoco_sim)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

set(MUJOCO_DIR "$ENV{HOME}/opt/mujoco-4.2.0")
set(WIP_ROOT "$ENV{HOME}/wip-mujoco-wbc")
find_library(MUJOCO_LIB mujoco PATHS ${MUJOCO_DIR}/lib NO_DEFAULT_PATH REQUIRED)

add_executable(mujoco_sim_cpp src/mujoco_sim.cpp)
set_target_properties(mujoco_sim_cpp PROPERTIES INSTALL_RPATH ${MUJOCO_DIR}/lib)
target_include_directories(mujoco_sim_cpp PRIVATE ${MUJOCO_DIR}/include ${WIP_ROOT}/cpp)
target_link_libraries(mujoco_sim_cpp ${MUJOCO_LIB})
target_compile_definitions(mujoco_sim_cpp PRIVATE MODEL_PATH="${WIP_ROOT}/models/wip_planar.xml")
ament_target_dependencies(mujoco_sim_cpp rclcpp sensor_msgs)
install(TARGETS mujoco_sim_cpp DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
