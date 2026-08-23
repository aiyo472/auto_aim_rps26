cmake_minimum_required(VERSION 3.10)
project(rm_utils)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O3)
endif()

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# find package
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(OpenCV 4 REQUIRED)
find_package(Ceres REQUIRED)
find_package(rcpputils REQUIRED)
find_package(fmt REQUIRED)
find_package(spdlog REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(auto_aim_interfaces REQUIRED)

# include
include_directories(include)

# add_library(fytlogger SHARED
#   src/logger/logger_impl.cpp
#   src/logger/writer.cpp
#   src/logger/logger_pool.cpp
# )
# target_link_libraries(fytlogger fmt::fmt)
# ament_target_dependencies(fytlogger fmt)

# create rm_utils lib
# add_library(${PROJECT_NAME} SHARED
#   src/math/utils.cpp
#   src/math/pnp_solver.cpp
#   src/math/trajectory_compensator.cpp
#   src/math/manual_compensator.cpp
#   src/math/extended_kalman_filter.cpp
#   src/url_resolver.cpp
#   src/heartbeat.cpp
# )

add_library(${PROJECT_NAME} SHARED
  src/common.cpp
  src/math.cpp
  src/pnp_solver.cpp
  src/recorder.cpp
  src/filter/extended_kalman_filter.cpp
  src/filter/kalman_filter.cpp
  src/angle_optimizer.cpp
)

add_executable(game_state_simulator src/game_state_simulator.cpp)

set(dependencies
  rclcpp
  rcpputils
  Eigen3
  eigen3_cmake_module
  geometry_msgs
  Ceres
  OpenCV
  fmt
  spdlog
  yaml-cpp
  auto_aim_interfaces fmt
  spdlog
  yaml-cpp
  auto_aim_interfaces
)

ament_target_dependencies(${PROJECT_NAME} ${dependencies})
target_include_directories(${PROJECT_NAME} PUBLIC ${OpenCV_INCLUDE_DIRS} ${CERES_INCLUDE_DIRS})
target_link_libraries(${PROJECT_NAME}
  ${OpenCV_LIBS}
  ${CERES_LIBRARIES}
)

ament_target_dependencies(game_state_simulator rclcpp auto_aim_interfaces)

# Install include directories
install(DIRECTORY include/
  DESTINATION include
)

# Install libraries
install(TARGETS ${PROJECT_NAME}
  EXPORT ${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

install(TARGETS game_state_simulator
  DESTINATION lib/${PROJECT_NAME}
)
# install(TARGETS fytlogger
#   EXPORT fytlogger
#   LIBRARY DESTINATION lib
#   ARCHIVE DESTINATION lib
#   RUNTIME DESTINATION bin
#   INCLUDES DESTINATION include
# )

# export lib lib
ament_export_targets(${PROJECT_NAME} HAS_LIBRARY_TARGET)
# ament_export_targets(fytlogger HAS_LIBRARY_TARGET)
ament_export_dependencies(${dependencies} fmt)

ament_package()
