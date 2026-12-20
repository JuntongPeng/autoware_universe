#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
E2E_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
VENV_PY="${E2E_ROOT}/.venv/bin/python"

if [[ ! -x "${VENV_PY}" ]]; then
  echo "Missing ${VENV_PY}. Create it with: python3 -m venv --system-site-packages e2e/.venv && e2e/.venv/bin/pip install -r e2e/requirements.txt" >&2
  exit 1
fi

MODE="ros2"
PORT="8080"
BAG_DIR="${E2E_ROOT}/bags"
SENSOR_CONFIG=""
if [[ -f "${E2E_ROOT}/e2e_bringup/config/sensors.yaml" ]]; then
  SENSOR_CONFIG="${E2E_ROOT}/e2e_bringup/config/sensors.yaml"
fi
EXTRA_ARGS=()

while [[ $# -gt 0 ]]; do
  case "$1" in
    --mode)
      MODE="$2"
      shift 2
      ;;
    --port)
      PORT="$2"
      shift 2
      ;;
    --bag-dir)
      BAG_DIR="$2"
      shift 2
      ;;
    --sensor-config)
      SENSOR_CONFIG="$2"
      shift 2
      ;;
    *)
      EXTRA_ARGS+=("$1")
      shift
      ;;
  esac
done

mkdir -p "${BAG_DIR}"

# Always source ROS 2 & vehicle workspaces so hot-switching HIL <-> ROS 2 works from UI.
set +u
for setup_script in \
  "/opt/ros/humble/setup.bash" \
  "/home/dev/autoware/install/setup.bash" \
  "/home/dev/velodyne_ws/install/setup.bash" \
  "/home/dev/standard_ws/install/setup.bash" \
  "/home/dev/vimbax_ros2_driver/install/setup.bash" \
  "${E2E_ROOT}/install/setup.bash"; do
  if [[ -f "${setup_script}" ]]; then
    # shellcheck disable=SC1090
    source "${setup_script}"
  fi
done
set -u

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_LOCALHOST_ONLY=1
CYCLONE_CFG="${E2E_ROOT}/e2e_bringup/config/cyclonedds_localhost.xml"
if [[ -f "${CYCLONE_CFG}" ]]; then
  export CYCLONEDDS_URI="file://${CYCLONE_CFG}"
fi

SAFETY_LIB="${E2E_ROOT}/install/e2e_safety_supervisor/lib/libe2e_safety_supervisor.so"
export PYTHONPATH="${E2E_ROOT}/e2e_orchestrator:${PYTHONPATH:-}"

SENSOR_CFG_ARGS=()
if [[ -n "${SENSOR_CONFIG}" ]]; then
  SENSOR_CFG_ARGS=(--sensor-config "${SENSOR_CONFIG}")
fi

exec "${VENV_PY}" -m e2e_orchestrator \
  --host 0.0.0.0 \
  --port "${PORT}" \
  --mode "${MODE}" \
  --bag-dir "${BAG_DIR}" \
  --safety-lib "${SAFETY_LIB}" \
  "${SENSOR_CFG_ARGS[@]}" \
  "${EXTRA_ARGS[@]}"
