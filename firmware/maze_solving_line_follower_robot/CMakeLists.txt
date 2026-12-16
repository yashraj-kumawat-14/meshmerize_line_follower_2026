cmake_minimum_required(VERSION 3.13)

include(pico_sdk_import.cmake)

project(maze_solving_line_follower_robot C CXX ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

add_executable(maze_solving_line_follower_robot
    line_follower.c
)

target_link_libraries(maze_solving_line_follower_robot
    pico_stdlib
    hardware_gpio
    hardware_pwm
    hardware_adc
    hardware_clocks
)

# Event log is printed over USB after each run (does not wait for a PC at boot)
pico_enable_stdio_usb(maze_solving_line_follower_robot 1)
pico_enable_stdio_uart(maze_solving_line_follower_robot 0)

pico_add_extra_outputs(maze_solving_line_follower_robot)