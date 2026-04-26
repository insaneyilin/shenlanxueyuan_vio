cmake_minimum_required(VERSION 3.16)
project(imu_hw_test LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Eigen3 REQUIRED NO_MODULE)

add_executable(imu_hw_test
    imu.cpp
    utilities.cpp
    imu_test_main.cpp
)

target_include_directories(imu_hw_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(imu_hw_test PRIVATE Eigen3::Eigen)
