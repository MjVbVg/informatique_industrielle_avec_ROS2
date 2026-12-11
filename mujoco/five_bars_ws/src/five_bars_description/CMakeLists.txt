cmake_minimum_required(VERSION 3.16)
project(five_bars_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config meshes mjcf urdf tools
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  # Tests de style (ament_lint_common) : flake8, pep257, cpplint, cppcheck, xmllint, lint_cmake.
  # Exclus : copyright (aucun fichier n'a d'en-tête de licence) et uncrustify (mise en forme
  # automatique du C++, redondant avec cpplint). pep257 est lancé à part pour ignorer D213 :
  # le projet met le résumé des docstrings sur la première ligne (ROS 2 : sur la deuxième).
  # flake8 : configuration commune du projet, five_bars_ws/ament_flake8.ini.
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_flake8_CONFIG_FILE ${CMAKE_CURRENT_SOURCE_DIR}/../../ament_flake8.ini)
  set(AMENT_LINT_AUTO_EXCLUDE ament_cmake_copyright ament_cmake_uncrustify ament_cmake_pep257)
  ament_lint_auto_find_test_dependencies()
  find_package(ament_cmake_pep257 REQUIRED)
  ament_pep257(--add-ignore D213)

  find_package(ament_cmake_pytest REQUIRED)
  # URDF (xacro) cohérent avec geometry.yaml et le modèle géométrique direct
  ament_add_pytest_test(test_urdf test/test_urdf.py TIMEOUT 60)
endif()

ament_package()
