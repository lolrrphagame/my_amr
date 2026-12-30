cmake_minimum_required(VERSION 3.5)
project(my_amr)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rcl REQUIRED)

add_library(amr_take_velocity SHARED src/take_velocity.c)
set_property(TARGET amr_take_velocity PROPERTY C_STANDARD 11)
ament_target_dependencies(amr_take_velocity geometry_msgs rcl)
target_link_libraries(amr_take_velocity ${geometry_msgs_TARGETS})
install(TARGETS amr_take_velocity LIBRARY DESTINATION lib)
option(AMR_BUILD_NAV_CONTROLLER "Build the laptop Nav2 and RViz plugins" ON)
if(AMR_BUILD_NAV_CONTROLLER)
  find_package(nav2_core REQUIRED)
  find_package(nav2_regulated_pure_pursuit_controller REQUIRED)
  find_package(pluginlib REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(rviz_common REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(Qt5 REQUIRED COMPONENTS Widgets)

  add_library(my_amr_feasible_rpp SHARED src/feasible_rpp.cpp)
  ament_target_dependencies(my_amr_feasible_rpp
    nav2_core nav2_regulated_pure_pursuit_controller pluginlib)
  pluginlib_export_plugin_description_file(nav2_core feasible_rpp.xml)
  find_package(std_srvs REQUIRED)
  add_library(my_amr_drive_panel SHARED src/drive_panel.cpp)
  ament_target_dependencies(my_amr_drive_panel pluginlib rclcpp rviz_common std_msgs std_srvs)
  target_link_libraries(my_amr_drive_panel Qt5::Widgets)
  pluginlib_export_plugin_description_file(rviz_common drive_panel.xml)
  install(TARGETS my_amr_feasible_rpp my_amr_drive_panel LIBRARY DESTINATION lib)
endif()

# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # uncomment the line when a copyright and license is not present in all source files
  #set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # uncomment the line when this package is not in a git repo
  #set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(
  DIRECTORY config description launch worlds
  DESTINATION share/${PROJECT_NAME}
)
install(FILES tests/fixtures/qr_phase8a_payload.png
  DESTINATION share/${PROJECT_NAME}/qr_fixtures)
ament_python_install_package(amr_bringup)
install(PROGRAMS scripts/activate scripts/amr_bringup_pi scripts/amr_bringup_health scripts/amr_save_map
  scripts/amr_qr_detector.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
