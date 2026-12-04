cmake_minimum_required(VERSION 3.8)
project(autonomy_repo)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)


install(PROGRAMS
    scripts/heading_controller.py
    scripts/p3_plot.py
    scripts/navigator.py
    scripts/perception_controller.py
    scripts/frontier_exploration.py
    scripts/mission_manager.py
    scripts/mission_rules.py
    scripts/sim_detector.py
    scripts/mobilenet_camera.py
    scripts/road_marking_detector.py
    scripts/dashboard.py
    scripts/dashboard_server.py
    DESTINATION lib/${PROJECT_NAME}
)

install(FILES scripts/navigation_grid.py scripts/scan_guard.py scripts/exploration_planning.py
        scripts/road_markings.py
        scripts/semantic_road_map.py
        web/dashboard.html
        DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch rviz worlds configs
        DESTINATION share/${PROJECT_NAME})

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

ament_package()
