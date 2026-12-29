#!/usr/bin/env bash
set -euo pipefail

APP="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "${APP}/../.." && pwd)"

BACKEND="${KINOVA_SIM_BACKEND:-kinematic}"
MODE="${KINOVA_SIM_MODE:-s2}"
ROLE="${KINOVA_SIM_ROLE:-student}"
HOST="${KINOVA_SIM_HOST:-127.0.0.1}"
PORT="${KINOVA_SIM_PORT:-}"
EXTERNAL_MC_RTC="${KINOVA_MC_RTC_EXTERNAL:-0}"
INSTANCE="${KINOVA_SIM_INSTANCE:-}"

usage() {
  cat <<'EOF'
Usage: run.sh [options]

Options:
  --backend NAME           kinematic (default) or mc_rtc
  --mode MODE              s1 or s2 (default: s2)
  --role ROLE              student (default) or instructor (saved demos and S2 auto capture)
  --host HOST              web server host (default: 127.0.0.1)
  --port PORT              default: 8101 for students, 8090 for instructors
  --instance NAME          use a named kinematic workspace instead of the role default
  --external-mc-rtc       connect to an already-running mc_mujoco process
  -h, --help               show this help

Examples:
  ./simulation/kinova_webapp/run.sh --mode s2 --role student
  ./simulation/kinova_webapp/run.sh --mode s2 --role instructor
  ./simulation/kinova_webapp/run.sh --backend kinematic --mode s1
  ./simulation/kinova_webapp/run.sh --backend kinematic --mode s1 \
    --instance student01 --host 0.0.0.0
  ./simulation/kinova_webapp/run.sh --backend mc_rtc --mode s2

The mc_rtc backend starts mc_mujoco automatically. For the two-terminal
debugging workflow, start scripts/run_mc_rtc_sim.sh separately and add
--external-mc-rtc here.

On a wildcard bind, the displayed student URL prefers an active Wi-Fi IPv4
address. Set KINOVA_SIM_PUBLIC_HOST to display a different classroom address.
EOF
}

student_host() {
  if [[ -n "${KINOVA_SIM_PUBLIC_HOST:-}" ]]; then
    printf '%s\n' "$KINOVA_SIM_PUBLIC_HOST"
    return
  fi
  if ! command -v ip >/dev/null 2>&1; then
    return
  fi

  local default_device interface address routed_address="" wired_address=""
  default_device="$(ip -4 route show default 2>/dev/null | awk '
    !found { for (i = 1; i < NF; i++) if ($i == "dev") { print $(i + 1); found = 1; break } }
  ' || true)"
  while read -r _ interface _ address _; do
    interface="${interface%%@*}"
    address="${address%%/*}"
    if [[ -d "/sys/class/net/$interface/wireless" || -e "/sys/class/net/$interface/phy80211" ]]; then
      printf '%s\n' "$address"
      return
    fi
    if [[ "$interface" == "$default_device" && -z "$routed_address" ]]; then
      routed_address="$address"
    fi
    if [[ -z "$wired_address" && -e "/sys/class/net/$interface/device" ]]; then
      wired_address="$address"
    fi
  done < <(ip -o -4 addr show up scope global 2>/dev/null || true)
  printf '%s\n' "${routed_address:-$wired_address}"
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
    --role)
      [[ $# -ge 2 ]] || { printf '%s\n' '--role requires a value' >&2; exit 2; }
      ROLE="$2"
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

if [[ "$ROLE" != "student" && "$ROLE" != "instructor" ]]; then
  printf 'Unknown role: %s (use student or instructor)\n' "$ROLE" >&2
  exit 2
fi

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
  if [[ -z "$PORT" ]]; then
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

if [[ -z "$PORT" ]]; then
  if [[ "$ROLE" == "instructor" ]]; then PORT=8090; else PORT=8101; fi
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

SERVER_ARGS=("${APP}/app/server.py" --backend "$BACKEND" --mode "$MODE" --role "$ROLE" --host "$HOST" --port "$PORT")
if [[ -n "$INSTANCE" ]]; then
  INSTANCE_DATA_DIR="${KINOVA_SIM_INSTANCE_DIR:-${APP}/var/instances}"
  mkdir -p "$INSTANCE_DATA_DIR"
  SERVER_ARGS+=(--data "${KINOVA_SIM_DATA:-${INSTANCE_DATA_DIR}/${INSTANCE}.json}")
fi

if [[ -n "$INSTANCE" ]]; then
  printf 'Instance: %s\n' "$INSTANCE"
fi

if [[ "$HOST" == "0.0.0.0" ]]; then
  DISPLAY_HOST="$(student_host)"
  if [[ -n "$DISPLAY_HOST" ]]; then
    printf '%s URL: http://%s:%s/\n' "${ROLE^}" "$DISPLAY_HOST" "$PORT"
  else
    printf '%s URL unavailable. Set KINOVA_SIM_PUBLIC_HOST to the classroom address.\n' "${ROLE^}" >&2
  fi
elif [[ -n "$INSTANCE" ]]; then
  printf 'URL: http://%s:%s/\n' "$HOST" "$PORT"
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

printf 'mc_rtc QP controller is ready. Starting web listener on %s:%s\n' "$HOST" "$PORT"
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
