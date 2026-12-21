#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
mkdir -p build
c++ -std=c++17 -Wall -Wextra -Werror -O2 tests/logic.cpp -o build/logic
build/logic
c++ -std=c++17 -Wall -Wextra -Werror -O2 tests/replay.cpp -o build/replay
build/replay ../../can-check/frames.csv 3
build/replay ../../can-check/rewired/frames.csv 2
if [ "$#" -gt 0 ]; then
  build/replay "$1" 3
  build/replay "$1" 2
  build/replay "$1" C
fi
