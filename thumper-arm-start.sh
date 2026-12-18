#!/bin/bash
# One-command start of the stand.
#
#   1. ros2 launch thumper_arm thumper_arm.launch.py   (background)
#        Gazebo, ros_gz_bridge, robot_state_publisher, ros2_control, RViz2
#   2. wait until arm_controller is active
#   3. ./sitl-start.sh                                  (this terminal)
#        ArduPilot SITL + MAVProxy console that drives the wheels
#
# Extra arguments go to the launch file, e.g.  ./thumper-arm-start.sh headless:=true
# SITL_START replaces the SITL script, WAIT_TIMEOUT is the controller wait in seconds.
set -euo pipefail
cd "$(dirname "$0")"

SITL_START="${SITL_START:-./sitl-start.sh}"
WAIT_TIMEOUT="${WAIT_TIMEOUT:-240}"

if [[ ! -f install/setup.bash ]]; then
  echo "Workspace is not built yet: run ./build-packages.sh first" >&2
  exit 1
fi
if [[ ! -f 3rdparty/ardupilot/Tools/autotest/sim_vehicle.py ]]; then
  echo "ArduPilot sources are missing: git submodule update --init --recursive" >&2
  exit 1
fi

# shellcheck disable=SC1091
source ./env.sh

ros2 launch thumper_arm thumper_arm.launch.py "$@" &
launch_pid=$!

stop_stand() {
  trap - EXIT INT TERM
  if kill -0 "${launch_pid}" 2>/dev/null; then
    kill -INT "${launch_pid}" 2>/dev/null || true
    for _ in $(seq 1 20); do
      kill -0 "${launch_pid}" 2>/dev/null || break
      sleep 0.5
    done
    kill -TERM "${launch_pid}" 2>/dev/null || true
  fi
  wait "${launch_pid}" 2>/dev/null || true
}
trap stop_stand EXIT INT TERM

echo "Waiting for arm_controller to become active (up to ${WAIT_TIMEOUT} s)..."
deadline=$((SECONDS + WAIT_TIMEOUT))
until ros2 control list_controllers 2>/dev/null | grep -q "arm_controller.*active"; do
  if ! kill -0 "${launch_pid}" 2>/dev/null; then
    echo "The launch file exited before the arm controller was ready" >&2
    exit 1
  fi
  if (( SECONDS > deadline )); then
    echo "arm_controller did not become active in time" >&2
    exit 1
  fi
  sleep 2
done

cat <<'EOF'

Simulation and ROS 2 side are up. ArduPilot SITL starts now.
In the MAVProxy console, after "ArduPilot Ready":
    mode MANUAL
    arm throttle        (repeat until the IMU checks settle, ~10 s)
    rc 3 1600           throttle forward
    rc 1 1400           steer
    rc 3 1500 / rc 1 1500   stop
Move the arm from a second terminal:
    ./arm-demo.sh                 (or: ros2 run thumper_arm arm_demo --sequence wave)

EOF

"${SITL_START}"
