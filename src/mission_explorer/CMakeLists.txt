cmake_minimum_required(VERSION 3.20)
project(mission_explorer)

#C++20 - the basic standard of the course.
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

ament_auto_add_library(mission_explorer_core
   src/map_memory.cpp
   src/contact_tracker.cpp
   src/direction.cpp
   src/dfs_planner.cpp
   src/ros_adapters.cpp
 )
target_include_directories(mission_explorer_core PUBLIC include)

ament_auto_add_executable(mission_explorer_node src/mission_explorer_node.cpp)
target_link_libraries(mission_explorer_node mission_explorer_core)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(map_memory_test test/map_memory_test.cpp)
  target_link_libraries(map_memory_test mission_explorer_core)
  ament_add_gtest(contact_tracker_test test/contact_tracker_test.cpp)
  target_link_libraries(contact_tracker_test mission_explorer_core)
  ament_add_gtest(direction_test test/direction_test.cpp)
  target_link_libraries(direction_test mission_explorer_core)
  ament_add_gtest(dfs_planner_test test/dfs_planner_test.cpp)
  target_include_directories(dfs_planner_test PRIVATE include)
  target_link_libraries(dfs_planner_test mission_explorer_core)
  ament_add_gtest(ros_adapters_test test/ros_adapters_test.cpp)
  target_link_libraries(ros_adapters_test mission_explorer_core)
endif()

ament_auto_package()
