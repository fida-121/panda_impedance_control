cmake_minimum_required(VERSION 3.8)
project(panda_impedance_control)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O2)
endif()

# =============================================================================
# Find dependencies
# =============================================================================
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(Franka REQUIRED)
find_package(Eigen3 REQUIRED)

# =============================================================================
# Hand-Guiding & Waypoint Recorder
# =============================================================================
add_executable(franka_waypoint_recorder
  src/franka_waypoint_recorder.cpp
)

target_include_directories(franka_waypoint_recorder PRIVATE
  ${EIGEN3_INCLUDE_DIRS}
)

target_link_libraries(franka_waypoint_recorder
  Franka::Franka
  Eigen3::Eigen
)

ament_target_dependencies(franka_waypoint_recorder
  rclcpp
)

# =============================================================================
# Cartesian Impedance Controller + GA Parameter Tuner
# =============================================================================
add_executable(impedance_ga_tuner
  src/impedance_ga_tuner.cpp
)

target_include_directories(impedance_ga_tuner PRIVATE
  ${EIGEN3_INCLUDE_DIRS}
)

target_link_libraries(impedance_ga_tuner
  Franka::Franka
  Eigen3::Eigen
)

ament_target_dependencies(impedance_ga_tuner
  rclcpp
)

# =============================================================================
# Install
# =============================================================================
install(TARGETS
  franka_waypoint_recorder
  impedance_ga_tuner
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

ament_package()
