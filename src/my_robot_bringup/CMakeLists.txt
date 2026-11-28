cmake_minimum_required(VERSION 3.8)
project(my_robot_bringup)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch rviz worlds config maps
  DESTINATION share/${PROJECT_NAME}/
)

install(
  PROGRAMS scripts/twist_stamper.py scripts/sim_wander.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_physical_lidar test/test_physical_lidar.py)
  ament_add_pytest_test(test_physical_navigation test/test_physical_navigation.py)
endif()

ament_package()
