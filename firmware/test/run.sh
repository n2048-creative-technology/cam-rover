#!/usr/bin/env bash
# Builds and runs the planner unit tests on the PC.
set -euo pipefail
cd "$(dirname "$0")/.."
out="$(mktemp -d)"
g++ -std=c++17 -Wall -Wextra -O1 -I lib/planner test/planner_test.cpp lib/planner/planner.cpp -o "$out/planner_test"
"$out/planner_test"
