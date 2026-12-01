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
option(AMR_BUILD_NAV_CONTROLLER "Build the laptop Nav2 controller plugin" ON)
if(AMR_BUILD_NAV_CONTROLLER)
  find_package(nav2_core REQUIRED)
  find_package(nav2_regulated_pure_pursuit_controller REQUIRED)
  find_package(pluginlib REQUIRED)

  add_library(my_amr_feasible_rpp SHARED src/feasible_rpp.cpp)
  ament_target_dependencies(my_amr_feasible_rpp
    nav2_core nav2_regulated_pure_pursuit_controller pluginlib)
  pluginlib_export_plugin_description_file(nav2_core feasible_rpp.xml)
  install(TARGETS my_amr_feasible_rpp LIBRARY DESTINATION lib)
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
ament_python_install_package(amr_bringup)
install(PROGRAMS scripts/activate scripts/amr_bringup_pi scripts/amr_bringup_health
  DESTINATION lib/${PROJECT_NAME})

ament_package()
