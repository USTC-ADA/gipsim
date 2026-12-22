#!/usr/bin/env bash
set -euo pipefail

echo "Running clang-format..."
find . \
    -type f \
    \( -name '*.cpp' -o -name '*.hpp' \) \
    \( -path './include/*' -o -path './src/*' \) \
    -exec clang-format -i {} +

echo "Running cmake-format..."
cmake-format -i ./CMakeLists.txt