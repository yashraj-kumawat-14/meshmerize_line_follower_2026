cmake_minimum_required(VERSION 3.13)

include(pico_sdk_import.cmake)

project(maze_solving_line_follower_robot C CXX ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

add_executable(maze_solving_line_follower_robot
    maze_solving_line_follower_robot.c
)

target_link_libraries(maze_solving_line_follower_robot
    pico_stdlib
    hardware_i2c
    hardware_adc
    hardware_gpio
)

pico_add_extra_outputs(maze_solving_line_follower_robot)