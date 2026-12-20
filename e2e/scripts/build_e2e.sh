#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
E2E_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

CCACHE_DISABLE=1 colcon --log-base "${E2E_ROOT}/log" build \
  --base-paths \
    "${E2E_ROOT}/e2e_proto" \
    "${E2E_ROOT}/e2e_sensor_hub" \
    "${E2E_ROOT}/e2e_recorder" \
    "${E2E_ROOT}/e2e_safety_supervisor" \
    "${E2E_ROOT}/e2e_bringup" \
  --build-base "${E2E_ROOT}/build" \
  --install-base "${E2E_ROOT}/install" \
  --packages-select e2e_proto e2e_sensor_hub e2e_recorder e2e_safety_supervisor e2e_bringup

echo "Built E2E ROS 2 packages into ${E2E_ROOT}/install"
