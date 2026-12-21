#!/usr/bin/env bash
set -euo pipefail
PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$PROJECT_ROOT"
PYTHON_BIN="${PYTHON_BIN:-python3}"
"$PYTHON_BIN" -c 'import sys; assert (3,10) <= sys.version_info[:2] <= (3,11), "Use Python 3.10 or 3.11"'
"$PYTHON_BIN" -m venv .venv
.venv/bin/python -m pip install --upgrade 'pip==25.3'
# CPU inference does not require CUDA or an NVIDIA GPU.
.venv/bin/python -m pip install 'torch==2.13.0+cpu' --index-url https://download.pytorch.org/whl/cpu
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python -m pip check
.venv/bin/python scripts/verify_release.py
printf '\nSetup complete. Activate with: source .venv/bin/activate\n'
