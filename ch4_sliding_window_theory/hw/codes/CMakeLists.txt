cmake_minimum_required(VERSION 3.14)
project(ch4_hessian_nullspace LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(Eigen3 REQUIRED)

add_executable(hessian_nullspace_test hessian_nullspace_test.cpp)
target_link_libraries(hessian_nullspace_test PRIVATE Eigen3::Eigen)

if(MSVC)
  target_compile_options(hessian_nullspace_test PRIVATE /W4)
else()
  target_compile_options(hessian_nullspace_test PRIVATE -Wall -Wextra -Wpedantic)
endif()
