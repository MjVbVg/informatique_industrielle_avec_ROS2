cmake_minimum_required(VERSION 3.16)
project(five_bars_control LANGUAGES CXX)

if(CMAKE_CXX_COMPILER_ID MATCHES "(GNU|Clang)")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(five_bars_kinematics REQUIRED)

# --- Nœud pen_controller : (x, y) du stylo -> (q1, q4) -> ros2_control ---
add_executable(pen_controller src/pen_controller.cpp)
target_compile_features(pen_controller PUBLIC cxx_std_17)
target_link_libraries(pen_controller
  rclcpp::rclcpp
  ${std_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  five_bars_kinematics::five_bars_kinematics)

# --- Nœud drawer : génère une forme (cercle) sur /pen_target ---
add_executable(drawer src/drawer.cpp)
target_compile_features(drawer PUBLIC cxx_std_17)
target_link_libraries(drawer
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS})

install(TARGETS pen_controller drawer DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
