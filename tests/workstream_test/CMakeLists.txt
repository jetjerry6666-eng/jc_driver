cmake_minimum_required(VERSION 3.8)
project(workstream_test)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(guide_robot_vision_msg REQUIRED)

add_subdirectory(${PROJECT_ROOT}/thirdparty/soem
    ${PROJECT_ROOT}/build/${TEST_TARGET}/thirdparty/soem)
add_subdirectory(${PROJECT_ROOT}/drivers/encos
    ${PROJECT_ROOT}/build/${TEST_TARGET}/drivers/encos)

add_executable(${PROJECT_NAME} main.cpp)
target_link_libraries(${PROJECT_NAME}
  motor
)

ament_target_dependencies(${PROJECT_NAME} rclcpp std_msgs guide_robot_vision_msg std_srvs)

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
