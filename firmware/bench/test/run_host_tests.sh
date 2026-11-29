#!/bin/bash
# PC test of the closed_loop_check decision code (steer_loop_core.h). No Teensy needed.
set -e
cd "$(dirname "$0")"
mkdir -p .host_build
g++ -std=c++17 -Wall -Wextra -Werror -O1 -o .host_build/test_steer_loop_core test_steer_loop_core.cpp
./.host_build/test_steer_loop_core
