cmake_minimum_required(VERSION 3.16)
project(five_bars_control LANGUAGES CXX)

if(CMAKE_CXX_COMPILER_ID MATCHES "(GNU|Clang)")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(five_bars_kinematics REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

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

# --- Nœud writer : suit une liste de points (écrire INSA) ---
add_executable(writer src/writer.cpp)
target_compile_features(writer PUBLIC cxx_std_17)
target_link_libraries(writer
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${sensor_msgs_TARGETS})

# --- Nœud pen_trace : tracé du stylo dans RViz ---
add_executable(pen_trace src/pen_trace.cpp)
target_compile_features(pen_trace PUBLIC cxx_std_17)
target_link_libraries(pen_trace
  rclcpp::rclcpp
  tf2_ros::tf2_ros
  ${geometry_msgs_TARGETS}
  ${visualization_msgs_TARGETS})

install(TARGETS pen_controller drawer pen_trace writer DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config rviz DESTINATION share/${PROJECT_NAME})

# --- Tests ---
if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_pen_controller.py TIMEOUT 60)
  # Point atteignable mais bras en collision -> refusé (juge : MuJoCo)
  add_launch_test(test/test_pen_controller_collisions.py TIMEOUT 120)
  # Saut de cible lointain -> vitesse et accélération des moteurs limitées, cible atteinte
  add_launch_test(test/test_pen_controller_motion_limits.py TIMEOUT 90)
endif()
ament_package()
