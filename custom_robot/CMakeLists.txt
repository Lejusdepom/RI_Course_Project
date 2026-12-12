cmake_minimum_required(VERSION 3.16)
project(custom_robot LANGUAGES CXX)

find_package(gz-sim8 8.15 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
find_package(gz-transport13 REQUIRED)
find_package(gz-msgs10 REQUIRED)

add_library(custom_cpu_lidar SHARED src/cpu_lidar.cpp)
target_compile_features(custom_cpu_lidar PRIVATE cxx_std_17)
target_compile_options(custom_cpu_lidar PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(custom_cpu_lidar PRIVATE gz-sim8::gz-sim8
  gz-plugin2::register gz-transport13::core gz-msgs10::gz-msgs10)
