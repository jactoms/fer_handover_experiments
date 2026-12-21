cmake_minimum_required(VERSION 3.10)
project(fer_handover_demo)

find_package(ament_cmake REQUIRED)

install(PROGRAMS scripts/handover_demo.py scripts/handover_real.py scripts/handover_tracker.py
  scripts/start_hand_on_follow.py
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
