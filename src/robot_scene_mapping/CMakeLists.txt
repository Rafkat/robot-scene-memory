cmake_minimum_required(VERSION 3.8)
project(robot_scene_mapping)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

add_library(
        occupancy_grid
        src/occupancy_grid.cpp
)

add_library(
        occupancy_mapper
        src/occupancy_mapper.cpp
)

add_executable(
        occupancy_mapper_node
        src/occupancy_mapper_node.cpp
)

target_include_directories(
        occupancy_grid PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

target_include_directories(
        occupancy_mapper PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

target_link_libraries(
        occupancy_mapper PUBLIC
        occupancy_grid
)

ament_target_dependencies(
        occupancy_mapper_node
        rclcpp
        nav_msgs
        sensor_msgs
        geometry_msgs
        tf2
        tf2_ros
        tf2_geometry_msgs
)

target_link_libraries(occupancy_mapper_node occupancy_mapper)

install(
        TARGETS occupancy_grid occupancy_mapper
        EXPORT export_occupancy_grid
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
)

install(
        DIRECTORY include/
        DESTINATION include
)

install(
        TARGETS occupancy_mapper_node
        DESTINATION lib/${PROJECT_NAME}
)

ament_export_targets(export_occupancy_grid HAS_LIBRARY_TARGET)
ament_export_include_directories(include)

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

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_occupancy_grid test/test_occupancy_grid.cpp)
  target_link_libraries(test_occupancy_grid occupancy_grid)

  ament_add_gtest(test_occupancy_mapper test/test_occupancy_mapper.cpp)
  target_link_libraries(test_occupancy_mapper occupancy_mapper)
endif()

ament_package()
