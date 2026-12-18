#!/bin/bash
# Move the arm through the named poses of config/arm_poses.yaml.
#   ./arm-demo.sh                          sequence "demo"
#   ./arm-demo.sh --sequence wave
#   ./arm-demo.sh --poses reach raise home --speed 0.4
#   ./arm-demo.sh --list
set -euo pipefail
cd "$(dirname "$0")"
# shellcheck disable=SC1091
source ./env.sh
exec ros2 run thumper_arm arm_demo "$@"
