#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
E2E_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

if [[ ! -f "${E2E_ROOT}/install/setup.bash" ]]; then
  echo "E2E workspace not built yet. Run: ${SCRIPT_DIR}/build_e2e.sh" >&2
  exit 1
fi

BAG_DIR="${E2E_ROOT}/bags"
mkdir -p "${BAG_DIR}"

set +u
if [[ -f "/opt/ros/humble/setup.bash" ]]; then
  # shellcheck disable=SC1091
  source "/opt/ros/humble/setup.bash"
fi
# shellcheck disable=SC1091
source "${E2E_ROOT}/install/setup.bash"
set -u

exec ros2 launch e2e_bringup e2e_data_collection.launch.xml \
  "bag_dir:=${BAG_DIR}" \
  "$@"
