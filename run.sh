#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
APP="${ROOT}/simulation/kinova_webapp"

BACKEND="${KINOVA_SIM_BACKEND:-kinematic}"
MODE="${KINOVA_SIM_MODE:-s2}"
HOST="${KINOVA_SIM_HOST:-127.0.0.1}"
PORT="${KINOVA_SIM_PORT:-8090}"
EXTERNAL_MC_RTC="${KINOVA_MC_RTC_EXTERNAL:-0}"
INSTANCE="${KINOVA_SIM_INSTANCE:-}"
PORT_EXPLICIT=0
[[ -n "${KINOVA_SIM_PORT:-}" ]] && PORT_EXPLICIT=1

usage() {
  cat <<'EOF'
Usage: run.sh [options]

Options:
  --backend NAME           kinematic (default) or mc_rtc
  --mode MODE              s1 or s2 (default: s2)
  --host HOST              web server host (default: 127.0.0.1)
  --port PORT              web server port (default: 8090)
  --instance NAME          isolated kinematic instance, e.g. student01
  --external-mc-rtc       connect to an already-running mc_mujoco process
  -h, --help               show this help

Examples:
  ./simulation/kinova_webapp/run.sh --backend kinematic --mode s1
  ./simulation/kinova_webapp/run.sh --backend kinematic --mode s1 \
    --instance student01 --host 0.0.0.0
  ./simulation/kinova_webapp/run.sh --backend mc_rtc --mode s2

The mc_rtc backend starts mc_mujoco automatically. For the two-terminal
debugging workflow, start scripts/run_mc_rtc_sim.sh separately and add
--external-mc-rtc here.
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --backend)
      [[ $# -ge 2 ]] || { printf '%s\n' '--backend requires a value' >&2; exit 2; }
      BACKEND="$2"
      shift 2
      ;;
    --mode)
      [[ $# -ge 2 ]] || { printf '%s\n' '--mode requires a value' >&2; exit 2; }
      MODE="$2"
      shift 2
      ;;
    --host)
      [[ $# -ge 2 ]] || { printf '%s\n' '--host requires a value' >&2; exit 2; }
      HOST="$2"
      shift 2
      ;;
    --port)
      [[ $# -ge 2 ]] || { printf '%s\n' '--port requires a value' >&2; exit 2; }
      PORT="$2"
      PORT_EXPLICIT=1
      shift 2
      ;;
    --instance)
      [[ $# -ge 2 ]] || { printf '%s\n' '--instance requires a value' >&2; exit 2; }
      INSTANCE="$2"
      shift 2
      ;;
    --external-mc-rtc)
      EXTERNAL_MC_RTC=1
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      printf 'Unknown option: %s\n' "$1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

if [[ -n "$INSTANCE" ]]; then
  if [[ "$BACKEND" != "kinematic" ]]; then
    printf '%s\n' '--instance is supported only with the kinematic backend.' >&2
    exit 2
  fi
  if [[ ! "$INSTANCE" =~ ^[A-Za-z0-9][A-Za-z0-9_-]{0,31}$ ]]; then
    printf 'Invalid instance name: %s\n' "$INSTANCE" >&2
    printf '%s\n' 'Use letters, numbers, hyphens, or underscores (maximum 32 characters).' >&2
    exit 2
  fi
  if [[ "$PORT_EXPLICIT" == "0" ]]; then
    suffix="${INSTANCE##*[!0-9]}"
    if [[ -z "$suffix" || "$suffix" == "$INSTANCE" ]]; then
      printf 'Instance name must end with a number when --port is omitted: %s\n' "$INSTANCE" >&2
      exit 2
    fi
    student_number=$((10#$suffix))
    base_port="${KINOVA_SIM_BASE_PORT:-8100}"
    if [[ "$student_number" -lt 1 || "$student_number" -gt 99 ]]; then
      printf 'Instance number must be between 01 and 99: %s\n' "$INSTANCE" >&2
      exit 2
    fi
    PORT=$((base_port + student_number))
  fi
fi

if [[ "$BACKEND" == "kinematic" ]] && pgrep -f '(^|/)(mc_kortex|mc_mujoco)( |$)' >/dev/null; then
  printf 'Stop mc_kortex or mc_mujoco before starting the kinematic simulator.\n' >&2
  exit 1
fi

if [[ "$BACKEND" == "kinematic" ]]; then
python3 - <<'PY'
import importlib.util
import sys

missing = [name for name in ("mujoco", "numpy", "cv2") if importlib.util.find_spec(name) is None]
if missing:
    print("Missing Python modules: " + ", ".join(missing), file=sys.stderr)
    print("Install the MuJoCo Python environment before running this app.", file=sys.stderr)
    raise SystemExit(1)
PY
else
  if [[ "$BACKEND" != "mc_rtc" ]]; then
    printf 'Unknown backend: %s\n' "$BACKEND" >&2
    exit 2
  fi
  if [[ -f /opt/ros/humble/setup.bash ]]; then
    # ROS setup scripts use unset variables internally.
    set +u
    source /opt/ros/humble/setup.bash
    set -u
  fi
  # Keep the gateway ROS logs writable and in the same local run directory as
  # the mc_mujoco child. This also makes the launcher work on teaching laptops
  # where ~/.ros is not writable.
  export ROS_LOG_DIR="${ROS_LOG_DIR:-/tmp/kinova_webapp_ros_logs}"
  mkdir -p "${ROS_LOG_DIR}"
  # Keep the gateway on the same ROS graph as run_mc_rtc_sim.sh. Without this,
  # two terminals can start with different DDS domains and the UI appears
  # connected while no command ever reaches the FSM.
  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
  # mc_rtc's local setup enables this for the simulator. Mirror it here so
  # the gateway and mc_mujoco use the same local-only DDS discovery policy.
  export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
  DDS_CONFIG="${ROOT}/calibration/charuco/config/cyclonedds.xml"
  if [[ -z "${CYCLONEDDS_URI:-}" && -f "${DDS_CONFIG}" ]]; then
    export CYCLONEDDS_URI="file://${DDS_CONFIG}"
  fi
fi

export PYTHONUNBUFFERED=1
if [[ -n "${KINOVA_SIM_PYTHON:-}" ]]; then
  PYTHON_BIN="${KINOVA_SIM_PYTHON}"
elif [[ "$BACKEND" == "mc_rtc" && -x /usr/bin/python3 ]]; then
  # ROS 2 Humble is installed for the system interpreter on the robot PC.
  # A classroom venv normally contains MuJoCo but not rclpy.
  PYTHON_BIN="/usr/bin/python3"
else
  PYTHON_BIN="python3"
fi

if [[ "$BACKEND" == "mc_rtc" ]]; then
  if ! "$PYTHON_BIN" -c 'import rclpy, geometry_msgs, std_msgs' >/dev/null 2>&1; then
    printf 'The mc_rtc backend needs a Python interpreter with ROS 2 packages (rclpy, geometry_msgs, std_msgs).\n' >&2
    printf 'Use /usr/bin/python3 or set KINOVA_SIM_PYTHON explicitly.\n' >&2
    exit 1
  fi
fi
if [[ "$MODE" != "s1" && "$MODE" != "s2" ]]; then
  printf 'Unknown classroom mode: %s (use s1 or s2)\n' "$MODE" >&2
  exit 2
fi

SERVER_ARGS=("${APP}/app/server.py" --backend "$BACKEND" --mode "$MODE" --host "$HOST" --port "$PORT")
if [[ -n "$INSTANCE" ]]; then
  INSTANCE_DATA_DIR="${KINOVA_SIM_INSTANCE_DIR:-${APP}/var/instances}"
  mkdir -p "$INSTANCE_DATA_DIR"
  SERVER_ARGS+=(--data "${KINOVA_SIM_DATA:-${INSTANCE_DATA_DIR}/${INSTANCE}.json}")
fi

if [[ "$HOST" == "0.0.0.0" ]]; then
  DISPLAY_HOST="${KINOVA_SIM_PUBLIC_HOST:-$(hostname -I 2>/dev/null | awk '{print $1}')}"
  DISPLAY_HOST="${DISPLAY_HOST:-ROBOT_PC_IP}"
else
  DISPLAY_HOST="$HOST"
fi

if [[ -n "$INSTANCE" ]]; then
  printf 'Instance: %s\n' "$INSTANCE"
  printf 'URL: http://%s:%s\n' "$DISPLAY_HOST" "$PORT"
fi

if [[ "$BACKEND" != "mc_rtc" || "$EXTERNAL_MC_RTC" == "1" ]]; then
  exec "$PYTHON_BIN" "${SERVER_ARGS[@]}"
fi

# One-command mc_rtc mode: keep the controller and web gateway together so a
# Ctrl+C closes both processes. The separate run_mc_rtc_sim.sh entry point is
# still available for debugging and for showing controller logs directly.
MC_LOG_DIR="${KINOVA_MC_RTC_LOG_DIR:-/tmp/kinova_webapp_ros_logs}"
mkdir -p "$MC_LOG_DIR"
MC_LOG_FILE="${MC_LOG_DIR}/mc_mujoco-$$.log"
MC_PID=""
SERVER_PID=""
stop_process() {
  local pid="$1"
  [[ -n "$pid" ]] || return 0
  kill -0 "$pid" 2>/dev/null || return 0

  # mc_mujoco normally exits on SIGINT. Escalate only if a process does not
  # leave after a short grace period, so Ctrl+C cannot leave a simulator behind.
  kill -INT "$pid" 2>/dev/null || true
  for _ in $(seq 1 20); do
    kill -0 "$pid" 2>/dev/null || return 0
    sleep 0.1
  done
  kill -TERM "$pid" 2>/dev/null || true
  for _ in $(seq 1 20); do
    kill -0 "$pid" 2>/dev/null || return 0
    sleep 0.1
  done
  kill -KILL "$pid" 2>/dev/null || true
}
cleanup() {
  local status=$?
  trap - INT TERM EXIT
  stop_process "$SERVER_PID"
  stop_process "$MC_PID"
  [[ -n "$SERVER_PID" ]] && wait "$SERVER_PID" 2>/dev/null || true
  [[ -n "$MC_PID" ]] && wait "$MC_PID" 2>/dev/null || true
  exit "$status"
}
trap cleanup INT TERM EXIT

printf 'Starting mc_rtc QP controller automatically.\n'
printf 'Controller log: %s\n' "$MC_LOG_FILE"
"${APP}/scripts/run_mc_rtc_sim.sh" >"$MC_LOG_FILE" 2>&1 &
MC_PID=$!

ready=0
for _ in $(seq 1 120); do
  if ! kill -0 "$MC_PID" 2>/dev/null; then
    printf 'mc_mujoco stopped before becoming ready. Last log output:\n' >&2
    tail -40 "$MC_LOG_FILE" >&2 || true
    exit 1
  fi
  if grep -Eq 'Starting state Initial|MyFirstFSMController init done' "$MC_LOG_FILE"; then
    ready=1
    break
  fi
  sleep 0.25
done

if [[ "$ready" != "1" ]]; then
  printf 'Timed out waiting for mc_rtc controller readiness.\n' >&2
  tail -40 "$MC_LOG_FILE" >&2 || true
  exit 1
fi

printf 'mc_rtc QP controller is ready. Starting web interface on http://%s:%s\n' "$HOST" "$PORT"
"$PYTHON_BIN" "${SERVER_ARGS[@]}" &
SERVER_PID=$!

while kill -0 "$SERVER_PID" 2>/dev/null; do
  if ! kill -0 "$MC_PID" 2>/dev/null; then
    printf 'mc_mujoco stopped; stopping the web interface.\n' >&2
    exit 1
  fi
  sleep 0.5
done

wait "$SERVER_PID"
