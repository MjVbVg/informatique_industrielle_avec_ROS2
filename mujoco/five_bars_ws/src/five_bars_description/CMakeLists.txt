cmake_minimum_required(VERSION 3.16)
project(five_bars_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config meshes mjcf urdf tools
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  # URDF (xacro) cohérent avec geometry.yaml et le modèle géométrique direct
  ament_add_pytest_test(test_urdf test/test_urdf.py TIMEOUT 60)
endif()

ament_package()
