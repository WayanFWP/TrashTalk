cmake_minimum_required(VERSION 3.10)
project(trashtalk CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
find_package(Threads REQUIRED)
include_directories(include)

add_executable(trashtalk
    src/main.cpp
    src/robot_controller.cpp
    src/mock_hardware.cpp
    src/web_server.cpp
    src/controller_session.cpp
    src/shared_memory.cpp
    src/motion_control.cpp
    src/esp32_hardware.cpp
    src/motion_settings.cpp
)
target_link_libraries(trashtalk Threads::Threads)

add_executable(fsm_tests
    tests/fsm_tests.cpp
    src/robot_controller.cpp
    src/mock_hardware.cpp
)

# Phase 5: Pi-side closed loop against a physics model (no hardware needed)
add_executable(motion_control_tests
    tests/motion_control_tests.cpp
    src/motion_control.cpp
    src/robot_controller.cpp
)
