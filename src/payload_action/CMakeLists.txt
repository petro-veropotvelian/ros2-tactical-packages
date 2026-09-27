cmake_minimum_required(VERSION 3.20)
project(payload_action)

# C++20 - базовий стандарт курсу.
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

ament_auto_add_library(payload_action_core
   src/target_verificator.cpp
   src/ros_adapters.cpp
)

target_include_directories(payload_action_core PUBLIC include)

ament_auto_add_executable(payload_action_node src/payload_action_node.cpp)
target_link_libraries(payload_action_node payload_action_core)

if(BUILD_TESTING)
   find_package(ament_cmake_gtest REQUIRED)
   ament_add_gtest(target_verificator_test test/target_verificator_test.cpp)
   target_link_libraries(target_verificator_test payload_action_core)
   ament_add_gtest(ros_adapters_pa_test test/ros_adapters_pa_test.cpp)
   target_link_libraries(ros_adapters_pa_test payload_action_core)
endif()

ament_auto_package()
