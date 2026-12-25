#!/bin/bash
set -eu
test "$1" = --authorized
for m in m4_dwb m5_rpp; do
  python3 -Bu host/v3d.py v4b_baselines/recovery01/$m --authorized
done
