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
  ${sensor_msgs_TARGETS}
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
  ${std_msgs_TARGETS}
  ${visualization_msgs_TARGETS})

install(TARGETS pen_controller drawer pen_trace writer DESTINATION lib/${PROJECT_NAME})
# --- Nœud insa_reel (Python) : INSA sur le robot réel, posture « bras droit replié » ---
install(PROGRAMS scripts/insa_reel.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config rviz DESTINATION share/${PROJECT_NAME})

# --- Tests ---
if(BUILD_TESTING)
  # Tests de style (ament_lint_common) : flake8, pep257, cpplint, cppcheck, xmllint, lint_cmake.
  # Exclus : copyright (aucun fichier n'a d'en-tête de licence) et uncrustify (mise en forme
  # automatique du C++, redondant avec cpplint). pep257 est lancé à part pour ignorer D213 :
  # le projet met le résumé des docstrings sur la première ligne (ROS 2 : sur la deuxième).
  # flake8 : configuration commune du projet, five_bars_ws/ament_flake8.ini.
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_flake8_CONFIG_FILE ${CMAKE_CURRENT_SOURCE_DIR}/../../ament_flake8.ini)
  set(AMENT_LINT_AUTO_EXCLUDE
    ament_cmake_copyright ament_cmake_uncrustify ament_cmake_pep257 ament_cmake_cpplint)
  ament_lint_auto_find_test_dependencies()
  find_package(ament_cmake_pep257 REQUIRED)
  ament_pep257(--add-ignore D213)
  # cpplint lancé à part pour ne pas vérifier lui non plus les en-têtes de licence
  find_package(ament_cmake_cpplint REQUIRED)
  ament_cpplint(FILTERS "-legal/copyright")

  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_pen_controller.py TIMEOUT 60)
  # Les tests suivants importent des modules de test/ (project_config.py, expected_failure.py)
  set(_test_helpers ${CMAKE_CURRENT_SOURCE_DIR}/test)
  # Point atteignable mais bras en collision -> refusé (juge : MuJoCo)
  add_launch_test(test/test_pen_controller_collisions.py TIMEOUT 120
    APPEND_ENV PYTHONPATH=${_test_helpers})
  # Saut de cible lointain -> vitesse et accélération des moteurs limitées, cible atteinte
  add_launch_test(test/test_pen_controller_motion_limits.py TIMEOUT 90
    APPEND_ENV PYTHONPATH=${_test_helpers})
  # Code existant : angles envoyés, refus hors débattements, valeurs par défaut = geometry.yaml
  add_launch_test(test/test_pen_controller_commands.py TIMEOUT 90
    APPEND_ENV PYTHONPATH=${_test_helpers})
  # drawer : cercle de drawer.yaml (et valeurs par défaut) parcouru et atteignable
  add_launch_test(test/test_drawer.py TIMEOUT 60
    APPEND_ENV PYTHONPATH=${_test_helpers})
  # writer : suit les points d'insa.yaml à la bonne vitesse, stylo levé/baissé
  add_launch_test(test/test_writer.py TIMEOUT 120
    APPEND_ENV PYTHONPATH=${_test_helpers})
  # pen_trace : tracé RViz qui suit la TF du stylo
  add_launch_test(test/test_pen_trace.py TIMEOUT 60
    APPEND_ENV PYTHONPATH=${_test_helpers})
  # Validation de bout en bout : write.launch.py écrit INSA dans la simulation MuJoCo
  add_launch_test(test/test_write_insa_in_simulation.py TIMEOUT 180
    APPEND_ENV PYTHONPATH=${_test_helpers})
endif()
ament_package()

if(BUILD_TESTING)
  # ROS 2 désactive cppcheck 2.x par défaut (trop lent sur les gros projets) ;
  # le projet est petit : on l'active (variable lue par ament_cppcheck au lancement du test).
  set_tests_properties(cppcheck PROPERTIES ENVIRONMENT "AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS=1")
endif()
