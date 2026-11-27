#!/usr/bin/env bash
set -e
cd -- "$(dirname -- "$0")"
export OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=2
exec python3 -m d457_camera.app --connect "$@"
