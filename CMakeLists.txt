cmake_minimum_required(VERSION 3.10)
project(trashtalk CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)

find_package(Threads REQUIRED)

add_executable(trashtalk
    src/main.cpp
    src/robot_controller.cpp
    src/mock_hardware.cpp
    src/serial_hardware.cpp
    src/web_server.cpp
    src/controller_session.cpp
    src/shared_memory.cpp
    src/robot_config.cpp
    src/motion_control.cpp
)
target_include_directories(trashtalk PRIVATE include)
target_link_libraries(trashtalk PRIVATE Threads::Threads)

add_executable(fsm_tests
    tests/fsm_tests.cpp
    src/robot_controller.cpp
    src/mock_hardware.cpp
    src/serial_hardware.cpp
    src/controller_session.cpp
    src/shared_memory.cpp
    src/robot_config.cpp
    src/motion_control.cpp
)
target_include_directories(fsm_tests PRIVATE include)
target_link_libraries(fsm_tests PRIVATE Threads::Threads)

# Pi-side closed loop against a physics model (no hardware needed)
add_executable(motion_control_tests
    tests/motion_control_tests.cpp
    src/motion_control.cpp
    src/robot_controller.cpp
)
target_include_directories(motion_control_tests PRIVATE include)
