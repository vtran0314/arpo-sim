cmake_minimum_required(VERSION 3.20)
project(uav_swarm)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(uav_interface REQUIRED)

# --- C++ nodes ---
add_executable(uav_pathing_node src/uav_pathing_node.cpp)
target_link_libraries(uav_pathing_node PUBLIC
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${mavros_msgs_TARGETS}
  ${uav_interface_TARGETS})

add_executable(target_mover src/target_mover.cpp)
target_link_libraries(target_mover PUBLIC
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${mavros_msgs_TARGETS})

install(TARGETS uav_pathing_node target_mover
  DESTINATION lib/${PROJECT_NAME})

# --- Python subpackage (scenario_config / behavior_profiles / path_generator) ---
ament_python_install_package(${PROJECT_NAME})

# --- Python scripts ---
# Installed without the .py extension so `executable='<name>'` works.
install(PROGRAMS
  scripts/swarm_keyboard_interface.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME swarm_keyboard_interface)
install(PROGRAMS
  scripts/target_viz.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME target_viz)

# --- Launch + config ---
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_scenario_config test/test_scenario_config.py)
  ament_add_pytest_test(test_path_generator test/test_path_generator.py)
endif()

ament_package()
