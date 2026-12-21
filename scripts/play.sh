#!/usr/bin/env bash
set -euo pipefail
PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$PROJECT_ROOT"
if [[ ! -x .venv/bin/python ]]; then
  printf 'Run bash scripts/setup.sh first.\n' >&2
  exit 1
fi
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
if [[ $# -eq 0 ]]; then
  set -- --velocity 0 0 0
fi
exec .venv/bin/python scripts/sim2sim/play_mujoco.py --config configs/policy_humanoid.yaml "$@"
