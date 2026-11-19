#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
APP="${ROOT}/simulation/kinova_webapp"

if pgrep -f '(^|/)(mc_kortex|mc_mujoco)( |$)' >/dev/null; then
  printf 'Stop mc_kortex or mc_mujoco before starting the standalone simulator.\n' >&2
  exit 1
fi

python3 - <<'PY'
import importlib.util
import sys

missing = [name for name in ("mujoco", "numpy", "cv2") if importlib.util.find_spec(name) is None]
if missing:
    print("Missing Python modules: " + ", ".join(missing), file=sys.stderr)
    print("Install the MuJoCo Python environment before running this app.", file=sys.stderr)
    raise SystemExit(1)
PY

export PYTHONUNBUFFERED=1
exec python3 "${APP}/server.py" --host "${KINOVA_SIM_HOST:-127.0.0.1}" --port "${KINOVA_SIM_PORT:-8090}"
