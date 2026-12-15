#!/usr/bin/env bash
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
dest="$here/../../drone_ws/build/m2_tools"
mkdir -p "$dest"
g++ -std=c++17 -O2 "$here/read_tree.cpp" -loctomap -loctomath -o "$dest/read_tree.$$"
mv "$dest/read_tree.$$" "$dest/read_tree"
