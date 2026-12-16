cmake_minimum_required(VERSION 3.16)
project(five_bars_hardware LANGUAGES CXX)

if(CMAKE_CXX_COMPILER_ID MATCHES "(GNU|Clang)")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(DEPS hardware_interface pluginlib rclcpp rclcpp_lifecycle realtime_tools sensor_msgs std_msgs)
find_package(ament_cmake REQUIRED)
foreach(dep ${DEPS})
  find_package(${dep} REQUIRED)
endforeach()

add_library(${PROJECT_NAME} SHARED src/mujoco_topic_system.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(${PROJECT_NAME} PUBLIC
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  realtime_tools::realtime_tools
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS})

pluginlib_export_plugin_description_file(hardware_interface five_bars_hardware.xml)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(PROGRAMS scripts/dxl_calibration.py scripts/dxl_bridge.py
  DESTINATION lib/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${DEPS})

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

  find_package(ament_cmake_pytest REQUIRED)
  # dxl_calibration.py avec un faux bus Dynamixel (sans matériel)
  ament_add_pytest_test(test_dxl_calibration test/test_dxl_calibration.py TIMEOUT 60)
endif()
ament_package()

if(BUILD_TESTING)
  # ROS 2 désactive cppcheck 2.x par défaut (trop lent sur les gros projets) ;
  # le projet est petit : on l'active (variable lue par ament_cppcheck au lancement du test).
  set_tests_properties(cppcheck PROPERTIES ENVIRONMENT "AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS=1")
endif()
