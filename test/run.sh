#!/bin/sh
# Builds MazeRobot.ino for this computer and runs the tests. Needs only a C++ compiler.
# SERIAL=1 test/run.sh also shows the robot's debug output.
set -e
cd "$(dirname "$0")"
out=$(mktemp -d)
trap 'rm -r "$out"' EXIT
c++ -std=c++17 -Wall -Istubs test_maze_robot.cpp -o "$out/tests"
"$out/tests"
