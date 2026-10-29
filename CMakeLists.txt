cmake_minimum_required(VERSION 3.10)
project(trashtalk CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)

add_executable(trashtalk
    src/main.cpp
    src/robot_controller.cpp
    src/mock_hardware.cpp
)

add_executable(fsm_tests
    tests/fsm_tests.cpp
    src/robot_controller.cpp
    src/mock_hardware.cpp
)
