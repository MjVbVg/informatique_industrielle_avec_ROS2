cmake_minimum_required(VERSION 3.16)
project(five_bars_kinematics LANGUAGES CXX)

if(CMAKE_CXX_COMPILER_ID MATCHES "(GNU|Clang)")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# --- Bibliothèque C++ : modèles géométriques direct / inverse (à implémenter) ---
add_library(${PROJECT_NAME} SHARED src/kinematics.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

# --- Module Python équivalent ---
ament_python_install_package(${PROJECT_NAME})

# --- Tests : vérité terrain = simulation MuJoCo headless ---
if(BUILD_TESTING)
  # Tests de style (ament_lint_common) : flake8, pep257, cpplint, cppcheck, xmllint, lint_cmake.
  # Exclus : copyright (aucun fichier n'a d'en-tête de licence) et uncrustify (mise en forme
  # automatique du C++, redondant avec cpplint). pep257 est lancé à part pour ignorer D213 :
  # le projet met le résumé des docstrings sur la première ligne (ROS 2 : sur la deuxième).
  # flake8 : configuration commune du projet, five_bars_ws/ament_flake8.ini.
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_flake8_CONFIG_FILE ${CMAKE_CURRENT_SOURCE_DIR}/../../ament_flake8.ini)
  set(AMENT_LINT_AUTO_EXCLUDE
    ament_cmake_copyright ament_cmake_uncrustify ament_cmake_pep257 ament_cmake_cpplint
    ament_cmake_lint_cmake)
  ament_lint_auto_find_test_dependencies()
  # lint_cmake lancé à part : cmake/FindMuJoCo.cmake garde le nom du paquet MuJoCo
  # (find_package(MuJoCo), variables MuJoCo_*), alors que lint_cmake veut FindMUJOCO.cmake.
  find_package(ament_cmake_lint_cmake REQUIRED)
  ament_lint_cmake("--filters=-convention/filename,-package/stdargs")
  find_package(ament_cmake_pep257 REQUIRED)
  ament_pep257(--add-ignore D213)
  # cpplint lancé à part pour ne pas vérifier lui non plus les en-têtes de licence
  find_package(ament_cmake_cpplint REQUIRED)
  ament_cpplint(FILTERS "-legal/copyright")

  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(five_bars_description REQUIRED)

  list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
  find_package(MuJoCo REQUIRED)
  message(STATUS "MuJoCo : ${MuJoCo_LIBRARY} (version ${MuJoCo_VERSION})")

  # share/five_bars_description/cmake/.. -> share/five_bars_description
  get_filename_component(_desc_share "${five_bars_description_DIR}/.." ABSOLUTE)
  set(FIVE_BARS_MJCF "${_desc_share}/mjcf/five_bars.xml")

  ament_add_gtest(test_kinematics_cpp test/test_kinematics.cpp TIMEOUT 300)
  target_link_libraries(test_kinematics_cpp ${PROJECT_NAME} MuJoCo::MuJoCo)
  target_compile_definitions(test_kinematics_cpp PRIVATE FIVE_BARS_MJCF_PATH="${FIVE_BARS_MJCF}")

  ament_add_pytest_test(test_kinematics_py test/test_kinematics.py
    TIMEOUT 300
    ENV FIVE_BARS_MJCF=${FIVE_BARS_MJCF})
endif()

ament_package()

if(BUILD_TESTING)
  # ROS 2 désactive cppcheck 2.x par défaut (trop lent sur les gros projets) ;
  # le projet est petit : on l'active (variable lue par ament_cppcheck au lancement du test).
  set_tests_properties(cppcheck PROPERTIES ENVIRONMENT "AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS=1")
endif()
