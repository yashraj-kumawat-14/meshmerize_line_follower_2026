#!/bin/sh
cd "$(dirname "$0")/sim" && gcc -O2 -Wall -Wextra -DHOST_SIM -I.. sim.c ../maze_solving_line_follower_robot.c \
  ../sensors.c ../control.c ../maze.c ../navigator.c -lm -o sim && ./sim "$@"
