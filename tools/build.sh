#!/bin/bash
# Build the router for this machine into plugins/bin. Windows: run in a MinGW shell.
set -e
cd "$(dirname "$0")/.."
mkdir -p plugins/bin
case "$(uname -s)" in
  Darwin) c++ -O3 -std=c++17 -arch arm64 -arch x86_64 -o plugins/bin/pathfinder-router-macos src/router.cpp ;;
  Linux)  g++ -O3 -std=c++17 -static -pthread -o plugins/bin/pathfinder-router-linux-x64 src/router.cpp ;;
  *)      g++ -O3 -std=c++17 -static -s -o plugins/bin/pathfinder-router-windows-x64.exe src/router.cpp ;;
esac
ls -l plugins/bin
