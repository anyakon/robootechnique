#!/bin/bash
# Environment of the stand. Source it, do not run it:  source ./env.sh
#
#   ROS 2 Humble -> Gazebo Harmonic overlay with ros_gz / gz_ros2_control
#   (see README.md, GZ_WS overrides the search) -> this workspace.
#
# libArduPilotPlugin.so is found by the launch file itself; it is exported here
# only so that a plain `gz sim` finds it as well.

THUMPER_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# ROS setup scripts are not written for `set -u`; restore the caller's setting at the end
_thumper_nounset=0
case "$-" in *u*) _thumper_nounset=1 ;; esac
set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash

for candidate in "${GZ_WS:-}" /opt/gz_ws "${HOME}/gz_ws"; do
  if [[ -n "${candidate}" && -f "${candidate}/install/setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "${candidate}/install/setup.bash"
    break
  fi
done

if [[ -f "${THUMPER_ROOT}/install/setup.bash" ]]; then
  # shellcheck disable=SC1091
  source "${THUMPER_ROOT}/install/setup.bash"
fi

AP_PLUGIN_DIR="${ARDUPILOT_GZ_PLUGIN_DIR:-${THUMPER_ROOT}/3rdparty/ardupilot_gazebo/build}"
if [[ -f "${AP_PLUGIN_DIR}/libArduPilotPlugin.so" ]]; then
  export GZ_SIM_SYSTEM_PLUGIN_PATH="${AP_PLUGIN_DIR}${GZ_SIM_SYSTEM_PLUGIN_PATH:+:${GZ_SIM_SYSTEM_PLUGIN_PATH}}"
fi
export THUMPER_ROOT

if [[ "${_thumper_nounset}" -eq 1 ]]; then
  set -u
fi
unset _thumper_nounset
