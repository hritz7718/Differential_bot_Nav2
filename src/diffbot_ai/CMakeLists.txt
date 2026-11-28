cmake_minimum_required(VERSION 3.8)
project(diffbot_ai)

find_package(ament_cmake REQUIRED)

# Scripts import each other by file name, so they are installed side by side.
install(
  PROGRAMS
    task_executor.py task_client.py ai_task_preview.py task_protocol.py
    approach_geometry.py rgbd_detection.py sim_color_detector.py world_model.py ros_images.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  FILES ai_pi.launch.py ai_laptop.launch.py sim_ai.launch.py
  DESTINATION share/${PROJECT_NAME}/launch
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_approach_geometry test_approach_geometry.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
  ament_add_pytest_test(test_task_protocol test_task_protocol.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
  ament_add_pytest_test(test_ros_images test_ros_images.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
  ament_add_pytest_test(test_world_model test_world_model.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
endif()

ament_package()
