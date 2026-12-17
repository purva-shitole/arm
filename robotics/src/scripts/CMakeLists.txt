cmake_minimum_required(VERSION 3.8)
project(scripts)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

# Install Python scripts
install(PROGRAMS
    src/cmd_vel.py
    DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
    src/control.py
    DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
    src/radius.py
    DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
    src/task1c.py
    DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
    src/multiplegoal.py
    DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
    src/goal.py
    DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
    src/goal_based.py
    DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
    src/drawpath.py
    DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
    src/drawpathrviz.py
    DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
    src/ik_eqn2.py
    src/ir_detector.py
    src/ir_publisher.py
    src/led_node.py
    src/mot_driver.py
    src/ir_joystic.py
    src/test.py
    src/steps_input.py
    src/last_coordinate.py
    src/multiplegoal3.py
    DESTINATION lib/${PROJECT_NAME}
)

ament_package()
