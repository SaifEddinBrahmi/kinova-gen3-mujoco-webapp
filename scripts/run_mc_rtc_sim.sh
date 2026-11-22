#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
MC_CONFIG="${KINOVA_MC_RTC_CONFIG:-${ROOT}/simulation/kinova_webapp/config/mc_rtc_sim.yaml}"

if [[ ! -f "${MC_CONFIG}" ]]; then
  printf 'mc_rtc configuration not found: %s\n' "${MC_CONFIG}" >&2
  exit 1
fi

if [[ -f /opt/ros/humble/setup.bash ]]; then
  # shellcheck disable=SC1091
  set +u
  source /opt/ros/humble/setup.bash
  set -u
fi

# Keep simulation logs local to the run. This avoids requiring a writable
# ~/.ros directory on teaching laptops or restricted environments.
export ROS_LOG_DIR="${ROS_LOG_DIR:-/tmp/kinova_webapp_ros_logs}"
mkdir -p "${ROS_LOG_DIR}"

# Use the workspace DDS settings by default so the simulation can share the
# same ROS graph as the webapp and the existing project tools.
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
DDS_CONFIG="${ROOT}/calibration/charuco/config/cyclonedds.xml"
if [[ -z "${CYCLONEDDS_URI:-}" && -f "${DDS_CONFIG}" ]]; then
  export CYCLONEDDS_URI="file://${DDS_CONFIG}"
fi

if [[ -f "${ROOT}/install/setup_mc_rtc.sh" ]]; then
  # shellcheck disable=SC1091
  set +u
  source "${ROOT}/install/setup_mc_rtc.sh"
  set -u
fi

# Keep the simulation controller's shared library paired with its private
# controller/state install. The physical install may contain a different
# controller ABI and must never satisfy this simulation dependency first.
SIM_CONTROLLER_LIB="${ROOT}/simulation/kinova_webapp/controller/install/lib"
if [[ -d "${SIM_CONTROLLER_LIB}" ]]; then
  export LD_LIBRARY_PATH="${SIM_CONTROLLER_LIB}:${LD_LIBRARY_PATH:-}"
fi

# Some teaching laptops expose a desktop X server but do not provide a usable
# hardware OpenGL context. Keep hardware rendering as the default and allow a
# deliberate software-rendering fallback for those machines.
if [[ "${KINOVA_MUJOCO_SOFTWARE_GL:-0}" == "1" ]]; then
  export LIBGL_ALWAYS_SOFTWARE=1
  printf 'Using software OpenGL for the MuJoCo renderer.\n'
fi

MC_MUJOCO="${KINOVA_MC_MUJOCO_BIN:-${ROOT}/install/bin/mc_mujoco}"
if [[ ! -x "${MC_MUJOCO}" ]]; then
  printf 'mc_mujoco executable not found: %s\n' "${MC_MUJOCO}" >&2
  exit 1
fi

printf 'Starting mc_rtc QP simulation with config: %s\n' "${MC_CONFIG}"
# The browser is the only visible interface for this app. MuJoCo still runs
# the physics and mc_rtc QP, but its native window is disabled. The browser
# receives a synchronized render from the webapp's read-only mirror.
MC_MUJOCO_ARGS=("-f" "${MC_CONFIG}" "--sync")
has_arg() {
  local wanted="$1"
  shift
  local arg
  for arg in "$@"; do
    [[ "${arg}" == "${wanted}" ]] && return 0
  done
  return 1
}

if [[ "${KINOVA_MC_RTC_GUI:-0}" != "1" ]] && ! has_arg "--without-mc-rtc-gui" "$@"; then
  MC_MUJOCO_ARGS+=("--without-mc-rtc-gui")
fi
if [[ "${KINOVA_MUJOCO_GUI:-0}" != "1" ]] && ! has_arg "--without-visualization" "$@"; then
  MC_MUJOCO_ARGS+=("--without-visualization")
fi
if ! has_arg "--with-collisions" "$@" && ! has_arg "--without-visuals" "$@"; then
  # Keep the previous TP launcher behavior: collision geometry is available
  # for inspection, while visual meshes remain enabled by default.
  MC_MUJOCO_ARGS+=("--with-collisions")
fi
exec "${MC_MUJOCO}" "${MC_MUJOCO_ARGS[@]}" "$@"
