#!/bin/sh
# Builds and runs the port 7 rules check (see ser3_rules_check.cpp). Run from anywhere.
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
J=$(cd "$HERE/../.." && pwd)
OUT=${TMPDIR:-/tmp}/ser3_rules_check
c++ -std=c++17 -Wall -I "$J/src/tubes" -o "$OUT" "$HERE/ser3_rules_check.cpp"
"$OUT"
