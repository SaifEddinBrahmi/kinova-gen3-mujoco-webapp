#!/usr/bin/env bash
set -euo pipefail

CONFIG_DIR="${HOME}/.config/mc_rtc/mc_mujoco"
CONFIG="${CONFIG_DIR}/mc_mujoco.yaml"
mkdir -p "${CONFIG_DIR}"

if [[ -f "${CONFIG}" ]]; then
  backup="${CONFIG}.bak.$(date +%Y%m%d_%H%M%S)"
  cp "${CONFIG}" "${backup}"
  printf 'Backed up existing MuJoCo view settings to %s\n' "${backup}"
fi

cat > "${CONFIG}" <<'YAML'
camera:
  # Use a free camera centered on the workcell. Tracking body 1 is model
  # dependent and can point away from the Kinova scene after XML merging.
  type: 0
  fixedcamid: -1
  trackbodyid: -1
  lookat: [0.30, 0.0, 0.35]
  distance: 1.25
  azimuth: -135.0
  elevation: -20.0
visualize:
  collisions: true
  visuals: true
  contact-points: false
  contact-forces: false
  contact-split: false
YAML

printf 'MuJoCo view reset: %s\n' "${CONFIG}"
printf 'Restart mc_mujoco after running this script.\n'
