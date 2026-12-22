#!/bin/bash
set -eu
cd "$(dirname "$0")/../../.."
mkdir -p .tmp/build
image=$(sed -n "s/^IMAGE='\(.*\)'/\1/p" src/tag_ch3_benchmark/scripts/runner.py)
docker run --rm --network none --pull=never --read-only --cpus=.5 --tmpfs /tmp \
  -u "$(id -u):$(id -g)" -e HOME=/tmp -e CMAKE_BUILD_PARALLEL_LEVEL=2 -e MAKEFLAGS=-j2 \
  -v "$PWD/src/tag_ch3_benchmark:/bench:ro" -v "$PWD/.tmp/build:/build" "$image" bash -ec '
source /opt/ros/jazzy/setup.bash
cmake -S /bench -B /build -DBUILD_TESTING=OFF
cmake --build /build --parallel 2 --target command_source'
