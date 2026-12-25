#!/bin/bash
set -eu
test "$1" = --authorized
for m in m2 m3; do
  python3 -Bu host/v3d.py v4a_ablation/$m --authorized
done
