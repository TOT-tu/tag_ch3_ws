#!/bin/bash
set -eu
cd "$(dirname "$0")/../../.."
image=$(sed -n "s/^IMAGE='\(.*\)'/\1/p" src/tag_ch3_benchmark/scripts/runner.py)
docker run --rm --network none --pull=never --read-only --cpus=.5 --tmpfs /tmp \
  -e HOME=/tmp -e ROS_DOMAIN_ID=219 -v "$PWD/src/tag_ch3_benchmark:/bench:ro" \
  -v "$PWD/.tmp/build/command_source:/command_source:ro" "$image" bash -ec '
source /opt/ros/jazzy/setup.bash
PYTHONPATH=/bench/scripts:$PYTHONPATH python3 -B /bench/tests/jazzy_smoke.py'
