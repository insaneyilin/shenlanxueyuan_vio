cmake_minimum_required(VERSION 3.14)
project(ch6_triangulation_hw LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Eigen3 REQUIRED)

add_executable(triangulate triangulate.cpp)
target_link_libraries(triangulate PRIVATE Eigen3::Eigen)
