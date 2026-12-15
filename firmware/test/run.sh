#!/bin/sh
# Builds and runs the firmware's tests on this computer:  sh firmware/test/run.sh
set -e
cd "$(dirname "$0")"
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
${CXX:-g++} -std=c++17 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined \
  test_core.cpp ../robot/src/*.cpp -o "$out/test_core"
"$out/test_core"
